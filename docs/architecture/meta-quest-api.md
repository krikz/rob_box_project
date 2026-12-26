# rob_box_quest — WebSocket / REST API контракт

> Companion-документ к [ADR-0027](../adr/0027-meta-quest-ar-control.md)
> и [ADR-0082](../adr/removed.md#0082-amendment-0027-meta-quest-api-drift-fix) (drift
> fix 2026-09-08, см. §13 «Amendment history»).
>
> Описывает **точный** wire-протокол между веб-клиентом (браузер desktop/планшет
> или Meta Quest WebXR) и сервисом `rob_box_quest` (Sound Pi с ADR-0159 PR-7, раньше Vision Pi). Это reference
> для реализации и для клиента; **обновляется при каждом изменении wire-протокола**.
> Каждое значимое изменение фиксируется amendment-ом (см. §13).
>
> **Phase status (raw-факт 2026-09-08, см. ADR-0082 §1.2):**
> - §1, §3, §4, §7, §8, §10, §11.1-11.2 — Phase 1 + 2, реализовано.
> - §5, §6, §9 — помечают per-cmd `phase N / implemented / planned`.
> - §12 — out of scope / not implemented / см. ADR-0027 §6 Q-вопросы.

## 1. Транспорт

- **Сетевой уровень:** HTTPS + WSS (WebSocket over TLS 1.3).
- **Endpoint:** `wss://10.1.1.12:8443/quest` (single endpoint, multiplexed).
- **Альтернативный HTTP-endpoint** (для healthcheck и pre-auth UI):
  `https://10.1.1.12:8443/healthz`, `https://10.1.1.12:8443/`.
- **TLS:** self-signed сертификат на Caddy (см. ADR-0027 §4.1). CN =
  `quest.rob_box.local`, SAN = `10.1.1.12` (сертификат, выпущенный до PR-7, несёт `10.1.1.11`; имя `quest.rob_box.local` в нём то же). Импортируется в Meta Quest
  через Settings → Privacy → Security → Trusted Sources (один раз).
- **Auth:** 6-значный PIN, передаётся в `HELLO`-фрейме.
- **Subprotocol:** `robbox-quest-v1` обязателен для Phase 1 (Quest →
  `rob_box_quest`). Phase 2 (Quest → `avatar_supervisor`) требует
  `robbox-quest-v2` (см. §11); mismatch → `ERROR{PROTOCOL_VERSION}` (§8).

## 2. Frame format (binary)

Единый формат для всех сообщений, оба направления:

```
[1 byte : type]
[4 bytes: stream_id (little-endian uint32)]
[varint : payload_len (LEB128)]
[payload_len bytes : payload]
```

- **`type`** — 1 байт, см. таблицу §3.
- **`stream_id`** — uint32, клиент и сервер используют **разные** диапазоны,
  чтобы не пересечься:
  - Client-initiated streams (commands): `0x0001..0x0FFF`
  - Server-initiated streams (data): `0x1000..0xFFFF`
  - `0x0000` зарезервирован для control-фреймов (`HELLO`, `WELCOME`,
    `GOODBYE`, `ERROR`).
- **`payload_len`** — LEB128 varint; позволяет payload до 16 MiB (для
  одного H.264 NAL-unit этого хватит с запасом; большие скан-блоки
  LiDAR режутся на ≤ 64 KiB чанки).
- **`payload`** — для `BINARY_FRAME` = сырой байтовый массив; для
  `JSON_CMD` / `HELLO` / `WELCOME` / `SUBSCRIBE` / `ERROR` = JSON
  (UTF-8, без BOM). **Не** MessagePack в payload — JSON человеко-читаем
  и проще дебажится из web-консоли; payload компактных потоков
  (LiDAR 2D-scan ~360 точек, voice_state event) и так влезает.
- **Топик в `BINARY_FRAME` определяется по `stream_id`** (см. §3, §4),
  а **не** по префиксу в payload. Ранние версии этого дока описывали
  4-байтовый `topic_id`-prefix внутри payload; в фактическом wire
  (`ws_server.py`, `wire/protocol.ts:8-14`) payload идёт как есть, и
  клиент маршрутизирует по `stream_id`, выданному в `subscribe_ack`.
  См. ADR-0082 §2.2 (drift fix 2026-09-08).

## 3. Frame types

| `type` | Имя | Направление | Payload schema |
|---|---|---|---|
| `0x01` | `HELLO` | client → server | `{client_version: "0.1.0", capabilities: ["webxr","hand_tracking"], session_pin: "123456", build: "f4b1b6e6a675"}`; `build` — имя сборки страницы, поля может не быть, см. §11.4 |
| `0x02` | `WELCOME` | server → client | `{server_version: "0.1.0", session_id: "<uuid4>", server_time_ms: 1234567890, robot_status: {...}, teleop_floor_held_by: "<client_id>"\|null, arbiter_silent: false, client_build: "f4b1b6e6a675"}`; `teleop_floor_held_by` — держатель руля по арбитру, `arbiter_silent: true` — консоль площадки не слышит арбитр робота и руля не знает, см. §5.2 и §5.3; `client_build` — имя сборки клиента, которую отдаёт консоль, поля может не быть, см. §11.4 |
| `0x03` | `SUBSCRIBE` | client → server | `{topic: "camera_rear"\|"camera_front"\|"lidar_2d"\|"lidar_3d"\|"voice_state"\|"robot_status"\|"person_detections", quality: "low"\|"med"\|"high", max_hz?: number, max_width?: number}` — `max_hz` см. §4.1, `max_width` см. §4.2 |
| `0x04` | `UNSUBSCRIBE` | client → server | `{topic: "..."}` |
| `0x10` | `BINARY_FRAME` | server → client | binary blob (raw bytes; topic определяется по `stream_id` из `subscribe_ack`, см. §4) |
| `0x11` | `JSON_CMD` | client → server | JSON object; `cmd` is one of the implemented commands catalogued in §5 |
| `0x12` | `JSON_EVENT` | server → client | см. §6 |
| `0x20` | `GOODBYE` | обе стороны | `{reason: "user_logout"\|"shutdown"\|"timeout"\|"auth_fail"}` |
| `0xFF` | `ERROR` | обе стороны | `{code: "AUTH_FAIL"\|"BAD_PAYLOAD"\|"RATE_LIMIT"\|"TOPIC_UNKNOWN"\|"FLOOR_HELD"\|"MODE_CONFLICT"\|"INTERNAL", message: "..."}` |
| `0x30` | `SET_MODE` | client → supervisor | msgpack `{client_id, mode: "off"\|"telegram_active"\|"avatar_present"\|"mixed"\|"teleop_only"\|"voice_only"}` |
| `0x31` | `ACQUIRE_FLOOR` | client → supervisor | msgpack `{client_id, floor: "teleop"\|"voice"}` |
| `0x32` | `RELEASE_FLOOR` | client → supervisor | msgpack `{client_id, floor: "teleop"\|"voice"}` |
| `0x33` | `STATE_UPDATE` | supervisor → client | msgpack `{state: <packed AvatarState>}` — публикуется на каждое изменение FSM/floor-ов + 1 Hz keep-alive |

> **AV-19 (issue #1911, ADR-0028 §4.4 S10)** — heartbeat-контракт:
> пока клиент держит `teleop_floor`, он шлёт `teleop_heartbeat` (см.
> §5 «JSON_CMD») не реже **10 Гц**. Сервер **пересылает** каждый такой
> фрейм в ROS-топик `/teleop_heartbeat` (msgpack `std_msgs/String`).
> Никакого «авто-loop» на сервере: источник живости — клиент. Если
> heartbeat не приходит > 500 мс — супервизор снимает `teleop_floor`
> (см. ADR-0028 §6 Q4, dead-man).

**Handshake:**

```
client → HELLO   (stream_id=0)
server → WELCOME (stream_id=0)
client → SUBSCRIBE(camera_rear)
client → SUBSCRIBE(lidar_2d)
client → SUBSCRIBE(robot_status)
server → BINARY_FRAME(camera_rear) ...    (loop)
server → JSON_EVENT(voice_state=idle)     (event)
client → JSON_CMD(teleop_twist)           (loop, 30 Hz max)
...
client → GOODBYE(reason="user_logout")
```

**FSM режимов супервизора** (источник истины —
[ADR-0028 §4.1](../adr/0028-avatar-supervisor.md#41-режимы-аватара-fsm)):

```mermaid
stateDiagram-v2
    [*] --> off
    off --> telegram_active : telegram_acquire_floor
    off --> avatar_present  : quest_acquire_floor
    telegram_active --> mixed : quest_acquire_floor (teleop only)
    telegram_active --> avatar_present : quest_acquire_full_floor
    avatar_present --> mixed : telegram_acquire_voice_floor
    avatar_present --> telegram_active : quest_release + telegram_holds
    mixed --> telegram_active : quest_release_teleop
    mixed --> avatar_present : telegram_release_voice
    telegram_active --> off : telegram_release (timeout 30s no activity)
    avatar_present --> off : quest_release (timeout 30s no activity)
    mixed --> off : both_release
```

`SET_MODE` (`0x30`) без согласования с FSM даёт `ERROR{MODE_CONFLICT}` (§8).

## 4. `BINARY_FRAME` — server → client data streams

Каждый server-initiated stream (после `SUBSCRIBE`) получает свой
`stream_id` из диапазона `0x1000..0xFFFF`. Клиент понимает, что именно
внутри `BINARY_FRAME`, по сохранённому в `subscribe_ack` соответствию
`stream_id → topic`. В payload нет дополнительного topic-tag: данные
передаются как есть.

Ранний вариант спецификации описывал `topic_id` — uint32 prefix внутри
payload. Он не является частью текущего wire-протокола и приведён только
как историческая причина amendment-а; ассоциация теперь задаётся через
`SUBSCRIBE`/`subscribe_ack`:

| Topic UI-name | stream_id (from `subscribe_ack`) | Формат data |
|---|---|---|
| `camera_rear` | `stream_id` из `subscribe_ack` | H.264 Annex-B NAL-units (один или несколько подряд; не Annex-B целиком, потому что клиент сам собирает Annex-B для MediaSource) |
| `camera_front` | `stream_id` из `subscribe_ack` | (Phase 2) — панорамная передняя камера |
| `camera_ceiling` | `stream_id` из `subscribe_ack` | JPEG bytes as-is из `/ceiling_camera/image_raw/compressed` (usb_cam → image_transport). ROS-стрим, НЕ прямое чтение `/dev/video0`: устройство держит контейнер `ceiling-camera` |
| `lidar_2d` | `stream_id` из `subscribe_ack` | little-endian float32: `[angle_min, angle_max, angle_inc, range_min, range_max, time_increment, scan_time, n_points]` + `n_points × float32 ranges` + `n_points × float32 intensities` (соответствует `sensor_msgs/LaserScan` ROS2 msg). **`n_points` — тоже float32**, весь заголовок однороден: читать его как uint32 нельзя. Углы — в осях корпуса (`base_link`): 0 — вперёд робота, плюс — влево; курс, с которым лидар стоит на корпусе (−7,7° на роботе, 0 на стенде), сервер уже прибавил, взяв его из `/tf_static` (`core/static_frames.py`). Дальность — от самого лидара: он стоит в 0,17 м позади центра робота, этот сдвиг прибавляет клиент (`lidar_payload.ts: scanToFloorPoints`) |
| `lidar_3d` | `stream_id` из `subscribe_ack` | zstd-compressed MessagePack: подвыборка PointCloud2 до 10k точек, `{n_points, frame_id, fields: ["x","y","z","intensity"], points: [[x,y,z,i], ...]}` |
| `map_2d` | `stream_id` из `subscribe_ack` | MessagePack `{resolution, width, height, origin_x, origin_y, robot_x, robot_y, robot_yaw, ts_ms, png?}` — SLAM-решётка `/rtabmap/map` как RGBA PNG + поза робота из tf `map → base_link`. Поле `png` необязательно: кадр БЕЗ него — лёгкое обновление позы (5 Гц, ~140 байт), кадр С ним — новая картинка карты. `robot_*` = `null`, если tf ещё не собрался |
| `robot_status` | `stream_id` из `subscribe_ack` | MessagePack `{battery_pct, battery_v, wifi_rssi, mode, vel_linear, vel_angular, ts_ms, robot_age_ms, supervisor_service, type_mismatch_count, dock_service}` — 1 Hz. `battery_pct` = `-1`, `battery_v` = `null` — источника заряда нет. `wifi_rssi` — уровень сигнала Wi-Fi **машины, где работает узел** (`/proc/net/wireless`), дБм; `0` — источника нет. У консоли площадки источник выключен (`wifi_iface: none`): там это сигнал площадки, а не робота (issue #5768). `robot_age_ms` — сколько миллисекунд назад узел получил `/odom` робота; `-1` — ещё не получал. У консоли площадки это показатель линка робот — площадка: мостик показывает его ячейкой «РОБОТ». Поле необязательное: без него (узел старше #5768) клиент показывает «—». `supervisor_service` — видна ли узлу служба `/supervisor/execute`, через которую идут руль и режимы (§5.2): `"ok"`; `"missing"` — служба не видна три проверки подряд (проверка раз в секунду), а арбитр при этом слышен; `"unknown"` — арбитр молчит, узел ещё не проверял или спросить нечем. При `missing` мостик пишет в ячейке «РУЛЬ» «НЕТ СЛУЖБЫ» и ставит строку тревоги «Служба руля не видна — руль недоступен»; свой уже взятый руль остаётся «МОЙ». Поле необязательное: без него (узел старше #5817) клиент считает `unknown` и ничего не показывает (issue #5817). `type_mismatch_count` — сколько тем и служб узел консоли и робот не слышат друг у друга из-за разных версий сообщения (сверка типов узла с графом ROS раз в 15 с; на Lyrical такие темы молча не работают — образ консоли собран не с того коммита, что платы). Больше нуля — мостик пишет в шестой ячейке таблицы «ВЕРСИИ: разные: N» красным (цель навигации важнее). Имена тем — в `/healthz` узла (`robot.type_mismatch`) и в его журнале. Поле необязательное: без него клиент считает 0 (эпик #6302). `dock_service` — виден ли узлу сервер стыковки робота (действие `/dock_robot`, opennav_docking): те же слова и то же правило, что у `supervisor_service`. При `missing` плитка «СТАНЦИЯ» гасит кнопки и пишет «НЕТ СТЫКОВКИ» (станции у робота пока нет); идущую стыковку отменить можно. Поле необязательное: без него клиент кнопки не гасит (#6302). То же слово — в `/healthz` узла (`robot.dock_service`) |
| `voice_state` | `stream_id` из `subscribe_ack` | MessagePack `{state: "idle"\|"listening"\|"thinking"\|"speaking"\|"denied", ts_ms, utterance_id?, holder_id?, detail?}` — event-driven. См. §6 `JSON_EVENT{type:voice_state}` для семантики `denied`/`holder_id`/`detail` (добавлены в PR #1930 + #1933 под аудит G8/G19, см. issue #1912). |
| `person_detections` | `stream_id` из `subscribe_ack` | MessagePack `{ts_ms, detections: [{id, cls, x, y, z, w, h, conf, name?, pid?}]}` — рамки детектора робота (`/vision/hailo/events`, #6037): `x, y` — центр, `w, h` — размер (доли кадра главной камеры), `z` — расстояние, м (−1 — неизвестно), `cls` — класс COCO или `face` (`name` — узнанное лицо, `pid` — id человека в базе лиц, `embedding_id`, не длиннее 64 знаков, #5767); кадры ≤5 Гц, пустой кадр — рамки погасить (`streams/detections.py`) |
| `nav_path` (topic_id `0x1104`) | `stream_id` из `subscribe_ack` | MessagePack `{frame: "map", n, xy: bin, ts_ms}` — глобальный план Nav2 из `/plan` (`nav_msgs/Path`, публикует `planner_server`). `xy` — `n` пар little-endian float32 `[x0, y0, x1, y1, …]` в кадре `map`, прорежено до ≤ 200 точек (первая и последняя сохраняются). `n = 0` — «пути нет» (цель завершилась), клиент гасит линию. Путь не в `map` сервер не шлёт. Клиент сам кладёт точки в `base_link` по позе из `map_2d` (issue #3151). План идёт от любой цели Nav2, не только поставленной из шлема: путь своей цели клиент держит, пока она жива, чужой — пока кадры свежее 3 с (issue #5660) |
| `costmap_local` (topic_id `0x1105`) | `stream_id` из `subscribe_ack` | MessagePack `{frame, res, w, h, ox, oy, cells: bin, rx, ry, ryaw, ts_ms}` — локальный костмап Nav2 из `/local_costmap/costmap` (`nav_msgs/OccupancyGrid`, окно 5×5 м, клетка 0,05 м). `cells` — `w·h` байт построчно от нижнего левого угла (`ox`, `oy`): 0 — свободно, 1…98 — раздутие, 99 — центр робота здесь задевает препятствие корпусом, 100 — препятствие, 255 — неизвестно. Решётку больше 256 клеток по стороне сервер не шлёт. Кадр — `frame` (обычно `odom`), не `map`; `rx`, `ry`, `ryaw` — поза робота в том же кадре из последнего `/odom`, по ней клиент кладёт решётку на пол. Поза `null` — одометрия в другом кадре, клиент слой не рисует (issue #5660) |
| `nav_local_path` (topic_id `0x1106`) | `stream_id` из `subscribe_ack` | MessagePack `{frame, n, xy: bin, rx, ry, ryaw, ts_ms}` — траектория контроллера Nav2 из `/local_plan` (`nav_msgs/Path`, DWB, горизонт 1,5 с). `xy` — как у `nav_path`, прорежено до ≤ 60 точек; `frame` и поза робота — как у `costmap_local`. Пустого кадра нет: контроллер перестаёт публиковать, и клиент гасит линию, не получив кадра за 1 с (issue #5660) |

### 4.1 Лимит частоты на поток: `SUBSCRIBE.max_hz` (issue #3150)

Оператор по интернету сам выбирает, сколько кадров ему нужно.
`SUBSCRIBE` принимает необязательное `max_hz` (кадров/с на эту сессию и
этот topic). Сервер (`server/stream_rate.py`, вызывается из
`broadcast_frame`) режет кадры у себя, до `ws.send_bytes`:

- поля нет, `≤ 0`, не число, bool, NaN/inf или `> 120` → без лимита;
- первый кадр после интервала уходит сразу; ранний кадр ложится в
  единственный слот ожидания (более свежий вытесняет старый) и
  выталкивается, когда интервал истёк — событийные потоки (`voice_state`,
  `map_2d`) не теряют последнее состояние;
- повторный `SUBSCRIBE` на тот же topic обновляет лимит (без `max_hz` —
  снимает), `stream_id` не меняется; `UNSUBSCRIBE` выбрасывает
  отложенный кадр;
- `subscribe_ack.max_hz` — действующий лимит; поля нет = без лимита.

Клиент (`state/subscription_manager.ts` + панель «ПОТОКИ» на мостике):
профили «LAN» (всё, полная частота), «Интернет» (главная камера 5 Гц,
лидар 5 Гц, карта, статус, голос, траектория контроллера 2 Гц, локальный
костмап; остальные камеры выкл.), «Минимум» (без видео: статус, лидар
2 Гц, карта, путь, голос; траектория контроллера и локальный костмап
выкл.), «Свой» (ручные правки); выбор хранится в
`localStorage["robbox.quest.subscriptions.v1"]`. Панель показывает кбит/с
и fps по каждому потоку (EMA по входящим `BINARY_FRAME`) и сумму; сумма
дублируется строкой `NET` в status HUD. `robot_status` и `voice_state` —
служебные: подписаны всегда и без лимита, строки на панели у них нет
(на панели восемь строк — больше при норме цели 64 dmm не входит), их
трафик входит в сумму (issue #5660).

### 4.2 Размер кадра камеры: `SUBSCRIBE.max_width` (issue #5788)

Кадр камеры в шлеме — это заливка текстуры на каждый кадр потока: 1280×720
— 3,7 МБ. Замер 14.12.2026 (Quest 2, 90 Гц, отчёты `client_report`): с такой
камерой шлем пропускает такт в 2,8 % кадров, с камерой 640×360 и без камер
— в 0,6 %. Экран-стена мостика с места оператора занимает в буфере глаза
около 800 точек по ширине — больше шлем показать не может.

`SUBSCRIBE` принимает необязательное `max_width` (точек, на эту сессию и
этот topic). Сервер (`server/stream_size.py`, вызывается из
`broadcast_frame`) уменьшает кадр у себя, до `ws.send_bytes`:

- действует только на потоках камер (`camera_*`); на остальных поле
  игнорируется, в ack его нет;
- поля нет, не число, bool, NaN/inf или значение вне 160…4096 → кадр идёт
  как есть;
- кадр шире `max_width` уменьшается с сохранением пропорций до чётных
  размеров (1280×720 при `max_width: 800` → 800×450): декод JPEG
  (в 1/2, 1/4, 1/8 размера — прямо из коэффициентов), усреднение
  `INTER_AREA`, JPEG с качеством `stream_resize_jpeg_quality` (параметр
  узла, по умолчанию 80);
- кадр не шире `max_width` уходит как есть, байт в байт — сервер ничего не
  увеличивает и зря не перекодирует;
- одинаковый `max_width` у нескольких сессий — одно перекодирование на
  кадр; сессия без `max_width` получает кадр робота нетронутым;
- повторный `SUBSCRIBE` на тот же topic обновляет размер (без `max_width` —
  снимает), `stream_id` не меняется. Сервер читает каждый `SUBSCRIBE`
  целиком, поэтому клиент шлёт `max_hz` и `max_width` вместе, даже если
  менялось одно;
- `subscribe_ack.max_width` — действующий размер; поля нет = кадр как есть
  (в том числе когда серверу нечем уменьшать: нет `cv2`);
- не JPEG или битый кадр уходит как есть; раз в минуту сервер пишет в журнал
  строку `quest: stream_resize topic=… 1280x720->800x450 frames=… ms=средн/наиб
  kb=до->после`.

Цена на консоли площадки — по строкам `stream_resize` её журнала
(14.12.2026, поток 10 кадров в секунду). Кадр камеры стенда 1280×720
(42–46 кБ): до 640×360 — в среднем 2,7–6,7 мс на кадр (наибольшее за
минуту 7,9–12,0 мс), до 320×180 — 1,4–4,6 мс. Кадр настоящей камеры робота
(174 кБ) до 640×360 — 11,8 мс (наибольшее 23,2 мс). Средние гуляют от
минуты к минуте вместе с загрузкой машины. Замер одного кадра в цикле без
пауз (78 кБ: 2,1 мс до 640×360, 5,2 мс до 800×450) цену в работе занижает.

Клиент (`scene/video_lod.ts`) раз в полсекунды считает, сколько точек
буфера кадра панель занимает по ширине (ширина панели × фокус проекции /
расстояние от головы до ближайшей точки панели), и просит ближайшую
ступень: 320, 480, 640, 800, 960, 1280, дальше — кадр как есть. Вверх
ступень меняется с запасом 10 %, вниз — как только хватает нижней. Размер
оператор не настраивает, в профили панели «ПОТОКИ» он не входит. Кадр
другого размера пересоздаёт текстуру панели (`scene/video_panel.ts`).
Для опыта в шлеме: `?cam_w=640` держит ширину на всех видеопотоках,
`?cam_w=full` — кадр как есть.

### 4.3 Время съёмки кадра камеры и шкала глубины (issue #5785)

Кадры `camera_rear` (цвет OAK-D) и `camera_oak_depth` (глубина OAK-D) несут
время съёмки — штамп ROS `header.stamp` кадра — комментарием JPEG сразу после
`SOI`: `FF FE <длина, 2 байта, big-endian> rbts:<секунды эпохи с шестью
знаками>` (например, `rbts:1797468556.475123`). Формат фрейма и каталог моста
не меняются: декодеры JPEG комментарий пропускают (проверено в Chrome,
`createImageBitmap`), клиент без поддержки его не читает. Уменьшение кадра
(§4.2) штамп переносит в новый JPEG (`streams/frame_stamp.py`). По штампу клиент
подбирает пару «цвет + глубина», снятую почти одновременно, для наложения
глубины на экран-стену.

Цвет глубины — по шкале в метрах, одной на все кадры: 0,3 м и ближе — синий
край шкалы JET, 5 м и дальше — красный; пиксели без данных — чёрные (на
наложении клиент делает их прозрачными). До #5785 цвет нормировался по 2/98
перцентилям каждого кадра, и одна и та же стена меняла цвет от кадра к кадру.

**Frequency policy:**

- `camera_rear`: до 30 fps (CBR), quality=high; 15 fps при quality=med;
  10 fps при quality=low.
- `map_2d`: поза — 5 Гц; PNG карты — не чаще 1 раза в 5 с (кодирование
  решётки 958×744 стоит ~60 мс на Pi) и повторно раз в 4 с, даже если
  карта не менялась. Повтор обязателен: BINARY_FRAME — не latched-топик,
  и клиент, подключившийся между двумя обновлениями rtabmap, иначе
  остался бы вообще без карты.
- `lidar_2d`: 10 Hz всегда (LiDAR физически столько даёт).
- `lidar_3d`: 2 Hz (тяжёлый, клиент может unsubscribe если не нужен).
- `robot_status`: 1 Hz всегда (пока не unsubscribe).
- `voice_state`: event-driven (только при смене состояния).
- `nav_path`: ≤ 2 Гц (на деле ~1 Гц — `RateController hz=1.0` в BT
  `navigate_to_pose_w_replanning.xml`), только пока есть подписчик
  (ROS-подписка на `/plan` создаётся по требованию, как у камер) и пока
  Nav2 планирует. Пустой кадр по завершении цели проходит мимо дросселя.
- `costmap_local`: ≤ 1 Гц (Nav2 публикует 2 раза в секунду; кадр
  100×100 — 10 КБ, то есть около 80 кбит/с), только пока есть подписчик.
- `nav_local_path`: ≤ 5 Гц (контроллер публикует 20 раз в секунду; кадр
  до 0,6 КБ), только пока есть подписчик и пока контроллер ведёт робота.
  Обе ROS-подписки создаются по требованию: слой никто не смотрит — тема
  не читается и через шлюз площадки не идёт.

**Backpressure:** если клиент не успевает читать, сервер применяет
`drop-oldest` политику для потоковых топиков (camera, lidar) — лучше
потерять кадр, чем копить очередь в RAM. Для `robot_status` и `voice_state`
— `drop-newest` (последний статус всегда интереснее).

**Ожидание клиента (issue #5718).** Оператор не смотрит на мостик дольше 15 с —
шлем снят (`XRSession.visibilityState == "hidden"`) или, вне сеанса XR, вкладка
в фоне либо плоскую страницу в шлеме не трогали указкой и клавишами 5 мин
(`FLAT_IDLE_MS`, #6221: браузер Quest не прячет плоскую страницу, когда шлем
засыпает; пульт `?desk=1` этого правила не знает), — и клиент шлёт `UNSUBSCRIBE` всем потокам, кроме служебных
(`robot_status`, `voice_state`). Сервер снимает ROS-подписки на камеры и слои
навигации, как при обычной отписке: темы перестают идти через шлюз площадки,
камеры на роботе перестают кодировать кадры. Оператор вернулся — клиент сразу
подписывается заново с прежними `max_hz`; карта приходит не позже чем через
`MAP_PNG_RESEND_PERIOD_S` (4 с). Настройки пульта «ПОТОКИ» ожидание не меняет.
Сеанс, руль и сторожа от ожидания не зависят: ping идёт как шёл.

**Шлем в ожидании отпускает связь (issue #6221).** Страница в шлеме (не пульт `?desk=1`), пробыв в ожидании ещё
20 с (`PARK_AFTER_STANDBY_MS`, всего ~35 с без взгляда) при невзведённом стике, закрывает сокет сама: `close(1000,
"standby")`, вход заново не назначается. Сервер видит обычное закрытие клиентом: сеанс снят, руль свободен,
`/healthz` — 0 сеансов. Оператор вернулся — вход сразу (1–2 с, как после обрыва). Пока связь отпущена, страница раз
в минуту спрашивает свой адрес мимо кэша и перезагружается, если консоль отдаёт другую сборку (#5735). Протокол не
менялся. Спящий шлем с плоской страницей (не XR) отпускает связь через 5 мин 35 с после последнего касания: 18.12.2026
шлем владельца спал на зарядке, а его страница с 16:13Z оставалась «видимой» и держала сеанс консоли — выкатка ждала.
Вернулся — указка над страницей выводит из ожидания сразу, без тика.

## 5. `JSON_CMD` — client → server

Сводный каталог ниже — machine-checkable часть контракта. Статус `implemented`
означает, что команда имеет ветку в `WSSServer._on_json_cmd` на дату
2026-09-08; `planned` означает намеренно не реализованную команду, которая
не должна использоваться клиентом. Каталог проверяется тестами WS-сервера.

| `cmd` | Статус | Фаза | Ответ / действие |
|---|---|---|---|
| `ping` | implemented | Phase 1 | обновляет watchdog |
| `stream_list` | implemented | Phase 2 / R10 | `JSON_EVENT{type: "stream_list"}` |
| `teleop_twist` | implemented | Phase 1 | публикует `cmd_vel_quest` при доступном floor |
| `teleop_heartbeat` | implemented | Phase 1 / AV-19 | relay в `/teleop_heartbeat` |
| `stop_emergency` | implemented | Phase 1 | аварийная остановка вне floor-gate, кто бы ни вёл робота |
| `reset_emergency` | implemented | #5812 | явное снятие ручной блокировки для текущего stop_id |
| `voice_ptt_start` / `voice_ptt_stop` | implemented | Phase 2.1+ | voice floor и audio routing |
| `voice_mode` | implemented | Phase 2.1+ | `voice_mode_ack` |
| `voice_listen_start` / `voice_listen_stop` | implemented | Phase 2.1+ / ADR-0071 | `voice_listen_ack` |
| `stream_select` | implemented | Phase 2 / R10 | `stream_select_ack` |
| `supervisor_set_mode` | implemented | Phase 2 / AV-16 | `supervisor_state` или `MODE_CONFLICT` |
| `supervisor_acquire_floor` | implemented | Phase 2 / AV-16 | `supervisor_state` или `FLOOR_HELD` |
| `supervisor_release_floor` | implemented | Phase 2 / AV-16 | `supervisor_state` или `FLOOR_HELD` |
| `supervisor_get_state` | implemented | Phase 2 / AV-16 | `supervisor_state` |
| `avatar_set_mode` | implemented | Phase 2 / AV-16 / voice-vr 09 | канонический алиас `supervisor_set_mode` (ADR-0080 §1.2); `supervisor_state` или `MODE_CONFLICT` |
| `avatar_acquire_floor` | implemented | Phase 2 / AV-16 / voice-vr 09 | канонический алиас `supervisor_acquire_floor`; `supervisor_state` или `FLOOR_HELD` |
| `avatar_release_floor` | implemented | Phase 2 / AV-16 / voice-vr 09 | канонический алиас `supervisor_release_floor`; `supervisor_state` или `FLOOR_HELD` |
| `list_voices` | implemented | Phase 2 / AV-27 | `voice_list` из локального snapshot |
| `set_voice` | implemented | Phase 2 / AV-27/28 | `voice_set_ack` или `voice_set_nack` |
| `voice_pipeline` | implemented | Phase 2.1+ / AV-28 | `voice_pipeline_ack` или `voice_pipeline_nack` |
| `preview_voice` | implemented | Phase 2 / AV-27 | preview audio events + `BINARY_FRAME` |
| `nav_goal` | implemented | Captain Bridge волна 2 / #3151 | `nav_goal_ack` или `nav_goal_nack`; дальше `nav_status` (Nav2 `navigate_to_pose`) |
| `nav_cancel` | implemented | Captain Bridge волна 2 / #3151 | `nav_cancel_ack`; итог своей цели — `nav_status{state:"canceled"}`; чужую поездку тоже останавливает |
| `dock` | implemented | Lyrical / #6302 | `dock_ack` или `dock_nack`; дальше `dock_status` (opennav_docking `dock_robot` / `undock_robot`) |
| `dock_cancel` | implemented | Lyrical / #6302 | `dock_cancel_ack`; итог — `dock_status{state:"canceled"}` |
| `client_report` | implemented | #5539 / #5579 | строка `quest: client_report …` в журнале узла; ответа нет (§7) |
| `client_journal` | implemented | #5672 | строки `quest: client_journal …` в журнале узла; ответа нет (§7) |
| `face_list` / `face_photo` | implemented | ADR-0135 / #6033, #6051, #6103 | список лиц (сегодня / все / без имени / кандидаты на склейку — `filter: "candidates"`, группы похожих лиц по всей базе: в строках `group`, `similarity`, `same_name`, в событии `groups`; страницы по 30 — `offset`, у владельца фильтр `all@30`) и снимок лица у владельца лиц `/perception/people` (`People.srv` OP_LIST / OP_PHOTO) → события `face_list` / `face_photo`, когда служба ответит (срок 8 с, не больше 4 вызовов в полёте; `rob_box_quest/faces_relay.py`) |
| `face_merge` | implemented | ADR-0135 / #6051, #6103 | склейка дублей «ОБЪЕДИНИТЬ» (до #6103 — «ОДИН ЧЕЛОВЕК») после подтверждения оператора на экране «ЛИЦА»: `source_ids` (до 12) вливаются в `target_id` (`People.srv` OP_MERGE, бэкап у владельца) → событие `face_merge` (срок 20 с; строка `quest: face_merge` в журнале узла) |
| `ui_button` | planned | Phase 2 / R14 | не реализовано; Q11 |
| `admin_logs` / `admin_logs_stop` | planned | Phase 2 / R14 | не реализовано; Q11 |
| `set_panel_topic` | planned | Phase 2 / R10 | заменено реализованным `stream_select` |

Команды со статусом `planned` остаются в каталоге только для явного
различения обещанного API и доступного API. На 2026-09-08 они не являются
частью wire-контракта и клиент не должен их отправлять.

```json
{
  "cmd": "teleop_twist",
  "ts_ms": 1234567890,
  "seq": 12345,
  "linear":  {"x": 0.5, "y": 0.0, "z": 0.0},
  "angular": {"x": 0.0, "y": 0.0, "z": 0.3},
  "deadman": true
}
```

`deadman: bool` — **диагностический** маркер совместимости. Семантика
безопасностного teleop-gate живёт в `avatar_arbiter` (ADR-0051): при
`require_teleop_floor=true` сервер не публикует `cmd_vel_quest`, если floor
занят другой сессией, и отправляет `ERROR{FLOOR_HELD}` не чаще 1 Гц.
Исторически `deadman` планировался как per-frame gate, но в текущем сервере
поле читается и явно не используется как gate (`ws_server.py:1655,1690,1703`).
Не удалять поле без отдельного compatibility amendment.

`seq: int` — монотонный sequence от клиента. В текущем контракте он
пробрасывается вместе с `ts_ms` в relay heartbeat для диагностики и метрик;
сервер **не** выполняет anti-replay и не отбрасывает повторный `seq`.
Throttle 30 Гц — ответственность клиента; серверный floor-gate и watchdog
остаются независимыми от `seq`.

**Что узел публикует в `cmd_vel_quest` и когда молчит (#5634).** Принятый `teleop_twist` публикуется сразу и
повторяется таймером 30 Гц, пока свеж (dead-man 0,5 с). Команды кончились — ещё 0,3 с нулей (`STOP_TAIL_S` в
`core/teleop.py`), чтобы робот встал сразу, а не по сроку контроллера, и дальше узел молчит. Сеанс, который команд
движения не слал, в `cmd_vel_quest` не пишет ничего.

Это важно для `twist_mux` на роботе: вход `quest` имеет приоритет 90 и срок 0,5 с, и пока в него идут сообщения —
хоть нулевые, — источники ниже (Nav2, голос, веб) не слышны. До #5634 нули шли 30 раз в секунду всё время, пока
открыт хоть один сеанс консоли: замер на роботе 13.12.2026 — один сеанс без руля, 181 сообщение за 6 с, вход `quest`
в диагностике `twist_mux` — `unmasked`. Открытая вкладка консоли глушила навигацию. Глушить источники ниже, пока
оператор держит руль, — дело замка `/teleop_lock` арбитра (ADR-0081) и нулевых twist, которые клиент сам шлёт во
взводе. Замер с роботом через консоль площадки из образа правки: взвод — вход `unmasked`, замок `locked`; взвод
снят, сеанс открыт — `masked`, `free`.

> **AV-19 — `teleop_twist` и `teleop_floor`.** При
> `require_teleop_floor=true` (ROS-параметр ноды
> `quest_node`, default `true`) и если руль в узле записан за другой
> сессией (первая вошедшая сессия записывается при `HELLO`, запись
> снимается с её концом — `core/avatar_arbiter.py`; свободную запись
> получает сессия, пришедшая с `teleop_twist`, `teleop_heartbeat` или
> `nav_goal`), сервер:
>
> 1. **Не** публикует `cmd_vel_quest` (robot не двигается).
> 2. Шлёт `ERROR{FLOOR_HELD}` **rate-limited** (≤ 1 Гц на сессию),
>    иначе на 30 Гц `teleop_twist` зальём сокет ошибками.
> 3. **Не** релеит `teleop_heartbeat` от этой сессии (клиент не
>    должен жить в логе супервизора как владелец floor).
>
> `stop_emergency` (§5) **всегда** в обход гейта — аварийная остановка
> обязана работать у любого клиента, у кого бы ни был floor.

```json
{
  "cmd": "teleop_heartbeat",
  "ts_ms": 1234567890,
  "seq": 12345
}
```

AV-19 (ADR-0028 §4.4 S10): клиент шлёт `teleop_heartbeat` 10 Гц пока
**ARM + floor наш**. Сервер пробрасывает каждый фрейм в ROS-топик
`/teleop_heartbeat` (`std_msgs/String`, JSON `{"client_id",
"ts_ms", "seq"}`). Клиент НЕ шлёт heartbeat в `armed_no_floor`,
`idle`, или `stopping` — иначе супервизор примет чужую сессию за
живого владельца и не снимет floor. Это **отдельный** контракт от
существующего ping/watchdog (`connection.ts`), их не смешивать.

Исключение — пульт `?desk=1` (issue #6123): он держит руль кнопкой «Взять руль», а взвод
ставит только на время нажатой стрелки. Пока руль у пульта (`floor` наш) и вкладка на
экране, пульт шлёт `teleop_heartbeat` 10 Гц и без взвода (`heartbeatCmd(now, holdingFloor)`):
иначе арбитр через 0,5 с снимает руль сторожем `dead_man_trip` (стенд HIL 17.12.2026 18:48Z).
Twist без взвода пульт не шлёт.

Симулятор мостика (`?sim=1`, `dev/mock_robot.ts`) держит того же сторожа: после явной заявки руля руль свободен,
если держатель дольше 0,5 с не прислал `teleop_heartbeat` или `teleop_twist` (`SIM_DEAD_MAN_TIMEOUT_MS`,
опция `deadManTimeoutMs`, 0 — без сторожа). Руль «наш с начала сеанса» — удобство симулятора, сторож его не трогает.

```json
{
  "cmd": "voice_mode",
  "ts_ms": 1234567890,
  "mode": "off" | "passthrough" | "ttts_proxy" | "stt_llm" | "llm_formalize"
}
```

Переключает параметр `voice_input_mode` в `dialogue_node` через
`set_parameters` (атомарно). Сервер отвечает `JSON_EVENT{type: "voice_mode_ack", mode: ...}`.

```json
{
  "cmd": "voice_ptt_start",
  "ts_ms": 1234567890,
  "mode": "radio" | "robot_voice"
}
```

Phase 2.1+. Заменяет старый `voice_ptt {state: start|stop}` (см. §11.2).
Edge-triggered: при `start` сервер публикует в `/audio/quest_in` до
получения `voice_ptt_stop`. `mode` определяет маршрут аудио-потока:

- `radio` — голос оператора → динамик робота (Passthrough/PTT);
- `robot_voice` — голос оператора → STT → LLM → TTS голосом робота.

При `mode=robot_voice` клиент ОБЯЗАН также отправить `voice_mode
{mode: "ttts_proxy"}` перед `voice_ptt_start` (или в одном батче) —
иначе supervisor оставит `voice_input_mode=respeaker` и STT не
услышит клиента (ADR-0028 §5).

```json
{
  "cmd": "voice_ptt_stop",
  "ts_ms": 1234567890,
  "mode": "radio" | "robot_voice"
}
```

Edge-triggered stop. Клиент ОБЯЗАН указать тот же `mode`, что и в
start (если рассогласование — сервер игнорирует и логирует).

```json
{
  "cmd": "set_voice",
  "ts_ms": 1234567890,
  "voice_id": "alena",
  "preset": "standard" | "friendly" | "authoritative" | "whisper",
  "language": "ru" | "en"   // AV-28 §P7 (см. §P7 ниже)
}
```

Phase 2 §4.3. Меняет активный голос TTS на сервере. `preset` опционален —
если не указан, сервер использует текущий preset голоса; `language` опциональна
(AV-28 §P7). Сервер отвечает `JSON_EVENT{type: "voice_set_ack", voice_id,
preset, language}` или `voice_set_nack` с reason.

> **§P7 (AV-28, фаза P7-full)** — расширение команды для стиля речи +
> языка вывода (фаза P7-simple смотри §3.4 AV-27). Дополнительные
> значения `preset`:
>
> | Поле | Допустимые значения |
> |---|---|
> | `preset` (AV-28) | `technical` \| `street` \| `caveman` \| `business` \| `philosopher` \| `lenin` (стиль речи из `voice_presets.yaml`) |
> | `language` | `ru` \| `en` (язык вывода LLM-перефразирования и TTS) |
>
> **voice-vr 21 / ADR-0080 §2.7 (актуализировано):** `dialogue_node` больше
> не имеет параметров `voice_preset` / `voice_output_language` (удалены), и
> supervisor больше не делает `SetParameters` — ни на `dialogue_node`, ни на
> любую другую ноду (инвариант ADR-0080 §1.6). Маршрут `UI → ws_server →
> Bridge → /avatar/set_voice_preset` (или `/avatar/set_voice_language`) →
> avatar_supervisor остался как легаси-приёмник: whitelist-валидация +
> `voice_set_ack`/`nack` для UI, но применённое значение больше никуда не
> пишется и не влияет на звучание. Реальный стиль/язык грип-пайплайна
> задаётся отдельным каналом — `/avatar/voice_pipeline` (issue #1989, см.
> `supervisor_node._on_grip_voice_pipeline`), читающим `voice_presets.yaml`
> напрямую через `grip_pipeline.load_voice_presets()`.
>
> Whitelist — единый источник `rob_box_core.bridge_protocol.VOICE_PRESET_IDS`/
> `VOICE_LANGUAGES` (зеркало `voice_presets.yaml`), ws_server и supervisor
> импортируют его, никаких локальных копий. Невалидное значение →
> `voice_set_nack{reason: "invalid_voice_preset" | "invalid_voice_language"}`,
> UI откатывает optimistic update.
>
> В режиме `voice_input_mode=quest_llm_formalize` следующая фраза оператора
> через STT → LLM (с выбранным промптом пресета) → TTS на выбранном языке.
> Подробнее — ADR-0027 §3.4.1 и спецификация формализатора (PR #1952).

```json
{
  "cmd": "list_voices",
  "ts_ms": 1234567890
}
```

Phase 2 §4.1. Запрос списка доступных голосов. Сервер отвечает
`JSON_EVENT{type: "voice_list", voices: [...], active_provider, active_voice}`,
где `voices[]` — массив `VoiceInfo` (`voice_id`, `display_name`, `language`,
`gender`, `description`, `presets?`, `provider?`).

Список — последний, что робот издал в `/voice/tts/voices`. Узел консоли отдаёт
его, пока у темы виден издатель (`tts_node`); издатель пропал — ещё
`voices_cache_ttl_sec` (300 с; 0 — без срока). Списка нет не из-за провайдера
(робот его не прислал, издатель пропал давно, провайдер только что сменился) —
`voices: []` и необязательное поле `error: "tts_unreachable"` (issue #5831):
клиент пишет «Робот не прислал список голосов». Пустой список самого провайдера —
`voices: []` без `error`: «Провайдер не отдаёт список голосов». `active_provider`
и `active_voice` — пустая строка, пока узел их не знает.

```json
{
  "cmd": "preview_voice",
  "ts_ms": 1234567890,
  "voice_id": "alena",
  "text": "Привет, оператор!",
  "request_id": "<uuid>"
}
```

Phase 2 §4.2. Сервер синтезирует `text` голосом `voice_id` и шлёт
аудио обратно через `JSON_EVENT{type:"preview_voice_audio", format,
seq, total}` + `BINARY_FRAME`. Финал — `preview_voice_done` или
`preview_voice_error`. `request_id` обязателен (клиент матчит
несколько параллельных preview).

```json
{
  "cmd": "stop_emergency",
  "ts_ms": 1234567890,
  "source": "controller_b" | "ui_button" | "client_lost"
}
```

Узел консоли публикует нулевую скорость в `cmd_vel_emergency`, отменяет свою цель Nav2 и общим «стой» останавливает
поездку, которую начал не мостик (ниже, «Nav-цель из VR»).
Стоп от кнопки переживает повторный вход. Сервер хранит его в памяти процесса.

При ручном стопе и при снятии сервер рассылает `JSON_EVENT` с полями `type="emergency_lock"`,
`active`, `owner` и `stop_id`. Вошедшему во время блокировки он сразу после WELCOME отправляет текущее
состояние. `owner` — серверный идентификатор сеанса первого нажатия. При повторном стопе `stop_id`
меняется, владелец сохраняется. Снятие обнуляет скорость и очищает обе строки.

```json
{"cmd":"reset_emergency","ts_ms":1234567890,"stop_id":"идентификатор из последнего emergency_lock"}
```

Снять блокировку может владелец стопа или текущий держатель руля. Идентификатор клиента из тела
команды не используется. При отказе только отправитель получает состояние с `reason="forbidden"`
или `reason="stale"` (стоп сменился или уже снят). Запрос не захватывает свободный руль.

```json
{
  "cmd": "stream_list",
  "ts_ms": 1234567890
}
```

Phase 2 (R10). Сервер отвечает `JSON_EVENT{type: "stream_list", items: [...]}`
— список стримов каталога. Каждый item приходит из `Bridge.available_streams()`.

Список — весь каталог, а не «что сейчас идёт»: у `camera_front` и `camera_oak_color` источника нет, подписка на них
подтверждается, кадров нет (замер 14.12.2026, issue #5752). Мостик список не запрашивает и
`stream_select` не шлёт: у каждой из трёх камер своё место в сцене, меню выбора потока у панели убрано (issue #5750).

#### Nav-цель из VR (`nav_goal` / `nav_cancel`, issue #3151)

```json
{ "cmd": "nav_goal", "ts_ms": 1234567890, "seq": 3, "x": 4.2, "y": -1.5, "yaw": 1.57, "frame": "map" }
{ "cmd": "nav_cancel", "ts_ms": 1234567890 }
```

- Клиент пересчитывает точку на полу (`base_link`) в `map` сам — по
  последней позе из `map_2d`; `frame` обязан быть `"map"` (иначе
  `nav_goal_nack{reason:"bad_frame"}`). `yaw` — радианы в `map`,
  сервер нормализует его в (−π, π].
- Гейт — тот же, что у `teleop_twist`: при `require_teleop_floor=true`
  цель принимается только от держателя `teleop_floor`
  (`nav_goal_nack{reason:"floor_held"}`); плюс emergency lock после
  `stop_emergency` до явного снятия, после срабатывания сторожа — до нового HELLO (`emergency_active`).
- Сервер → Nav2 action `navigate_to_pose` (`nav2_msgs/NavigateToPose`,
  bt_navigator). Не `/goal_pose`: у топика нет ни ответа «принял/отверг»,
  ни feedback, ни отмены. Нет action-сервера / `nav2_msgs` в образе →
  `nav_goal_nack{reason:"nav2_unavailable"}`.
- Новая цель поверх активной вытесняет её (штатно для Nav2); события
  вытесненной цели сервер не пересылает.
- `nav_cancel` — без floor-гейта (как `stop_emergency`). `stop_emergency`
  и watchdog-трип тоже отменяют активную nav-цель: одиночный Twist в
  `cmd_vel_emergency` живёт в twist_mux 0.1 с, после чего Nav2 поехал бы
  дальше.
- `stop_emergency` и `nav_cancel` останавливают и поездку, которую начал не
  мостик (голос, ТАРС, Telegram, поиск, «за мной»), — двумя независимыми
  дорогами (`rob_box_quest/robot_halt.py`): намерение «стой» в
  `/dialog/intent` (кончает и тул, который ставит цели) и прямая отмена целей
  всех действий движения Nav2 (`rob_box_nav_common/motion_halt.py`) — она
  работает и при упавшем голосе. `nav_status` о чужой поездке не приходит: о
  ней говорит `nav_activity` (§6). Сторож молчания снимает только цели самой
  консоли: чужая поездка от пропавшего шлема не зависит.

Клиент мостика (`webxr_client/src/nav/`) выставляет цель так:
взвести прицел (VR — A/X на любой руке, desktop — `G`) → trigger / ЛКМ
в пол (панель под лучом приоритетнее пола) → не отпуская, потянуть —
курс прибытия (натяг ≥ 0.3 м; без натяга — «по ходу движения» от робота
к точке) → отпустить — `nav_goal` ушёл, прицел разрядился (одна взводка —
одна цель). Цель дальше 20 м и цель по позе старше 1.5 с не отправляются.
Отмена — кнопка «ОТМЕНА НАВ» у левой руки (видна, пока робот едет — к цели
мостика или к чужой), `Shift+G` или аварийный стоп B/Y.

Второй способ — план этажа на экране-стене (issue #5766,
`docs/architecture/captain-bridge.md` §4.3): вкладка «ПЛАН ЭТАЖА» (desktop —
`K`) → курок по сохранённой точке или по любому месту карты → «ЕХАТЬ».
Уходит тот же `nav_goal`: `x`, `y` — точка в `map` как есть; `yaw` у
сохранённой точки — её собственный курс из `nav_waypoints`, у места на
карте — направление от робота к этому месту. Ограничения 20 м у плана нет
(цель выбирают на карте, а не лучом в пол); цель за краем карты и цель по
позе старше 1.5 с не отправляются. Правило руля то же: без `teleop_floor`
сервер отвечает `nav_goal_nack{reason:"floor_held"}`, и план показывает
отказ в строке подсказки.

Руль после цели (issue #5761, автопилот): пока `teleop_floor` у оператора, арбитр
держит `/teleop_lock` (twist_mux, приоритет 90), и Nav2 (приоритет 10) не слышен.
Поэтому клиент, получив `nav_goal_ack` своей живой цели, сам снимает взвод и шлёт
`avatar_release_floor` — робот едет к цели (`webxr_client/src/input/nav_autopilot.ts`;
на пульте `?desk=1` — так же). Взять руль снова, пока эта цель жива (клик стика,
«Взять руль»), — сначала `nav_cancel`, затем заявка на руль: иначе цель проснулась бы,
как только руль отпустят.

#### Докстанция с мостика (`dock` / `dock_cancel`, issue #6302)

```json
{ "cmd": "dock", "ts_ms": 1234567890, "seq": 5, "action": "dock" }
{ "cmd": "dock", "ts_ms": 1234567890, "seq": 6, "action": "undock" }
{ "cmd": "dock_cancel", "ts_ms": 1234567890 }
```

- `action: "dock"` — встать на станцию: сервер зовёт действие `dock_robot` (`nav2_msgs/DockRobot`, opennav_docking
  Nav2 1.5) по имени станции из своей базы (`use_dock_id`, `dock_id` — параметр узла консоли, по умолчанию
  `home`), с подъездом к точке ожидания (`navigate_to_staging_pose`, срок подъезда 120 с). `action: "undock"` —
  съехать: `undock_robot` (`nav2_msgs/UndockRobot`) с типом станции (`dock_type`, по умолчанию
  `simple_charging_dock`). Станция у робота одна, поэтому шлем шлёт только «что сделать».
- Гейт — тот же, что у `nav_goal`: держатель `teleop_floor` (`dock_nack{reason:"floor_held"}`) и emergency lock
  (`emergency_active`). Нет сервера стыковки или `DockRobot` в образе (Humble) — `dock_unavailable`; идёт другая
  стыковка или съезд — `dock_busy` (одна за раз). Своя nav-цель консоли снимается перед стыковкой: подъезд к станции —
  цель Nav2, и она вытеснила бы нашу.
- `dock_cancel` — без floor-гейта (как `nav_cancel`). `stop_emergency`, срабатывание сторожа и новая `nav_goal`
  тоже отменяют стыковку. Сторож моста считает идущую стыковку «консоль управляла роботом» (§7).
- Руль после `dock_ack` — как после `nav_goal_ack` (автопилот, issue #5761): клиент снимает взвод и отпускает руль,
  иначе замок руля глушит подъезд и заезд. Взять руль, пока стыковка идёт, — сначала `dock_cancel`.

Клиент мостика: в шлеме — мини-пульт «СТАНЦИЯ» справа от центра в полосе пультов
(`webxr_client/src/scene/dock_tile.ts`), на пульте `?desk=1` — блок «Станция» рядом с управлением; кнопки
«НА СТАНЦИЮ» / «СО СТАНЦИИ», пока стыковка идёт — «ОТМЕНА». Строка состояния — по `dock_status`: шаг стыковки
(«ЕДУ К СТАНЦИИ», «ИЩУ СТАНЦИЮ», «ЗАЕЗЖАЮ», «ЖДУ ЗАРЯД»), итог («НА СТАНЦИИ», «СЪЕХАЛ», «НЕ ВСТАЛ: не вижу
станцию»).

### 5.1. Supervisor-команды (Phase 2, subprotocol `robbox-quest-v2`)

Те же 4 supervisor-команды из §3 (`0x30`–`0x33`) доступны как `JSON_CMD`
для HTTP/REST-клиентов и для v1-инфраструктуры (`JSON_CMD` уже работает
в `rob_box_quest`). Бинарные frame-типы — preferred для Quest-клиента;
JSON-обёртка нужна для admin-панели и тестовых клиентов. Caddy/daemon
маршрутизирует их в `avatar_supervisor` (ROS 2 service proxy, ADR-0028 §4.4).

| `cmd` (JSON) | Эквивалент frame | Поля | Ошибки |
|---|---|---|---|
| `supervisor_set_mode` | `0x30 SET_MODE` | `client_id`, `mode` | `MODE_CONFLICT` (FSM отклонила) |
| `supervisor_acquire_floor` | `0x31 ACQUIRE_FLOOR` | `client_id`, `floor` | `FLOOR_HELD` (другой клиент) |
| `supervisor_release_floor` | `0x32 RELEASE_FLOOR` | `client_id`, `floor` | `FLOOR_HELD` (not_held_by_caller); идемпотентно для своего floor |
| `supervisor_get_state` | `0x33 STATE_UPDATE` | — | — (poll-эквивалент) |

Пример `supervisor_acquire_floor`:

```json
{"cmd": "supervisor_acquire_floor", "ts_ms": 1234567890, "seq": 12346, "client_id": "<uuid>", "floor": "teleop"}
```

Успех — клиент видит свой `client_id` в `state.floors.<floor>`
очередного `STATE_UPDATE` / `JSON_EVENT{type: "supervisor_state"}`.

### 5.2. Как клиент берёт и отдаёт руль (#5594)

Руль (`teleop_floor`) выдаёт только арбитр. Узел консоли ничего не решает: он передаёт заявку и рассылает
состояние.

| Шаг | Кто | Что происходит |
|---|---|---|
| вход | сервер | `WELCOME.teleop_floor_held_by` — держатель по последнему `/avatar/state` арбитра; `null` — руль свободен. Пока снимков арбитра не было (узел без арбитра), поле называет сессию, за которой руль записан в узле. Так — у консоли на роботе; у консоли площадки записи в узле нет, см. §5.3 |
| клик стика | клиент | руль свободен → `JSON_CMD{cmd:"avatar_acquire_floor", kind:"teleop"}`; плитка TELEOP — `ЖДУ РУЛЬ`; twist и heartbeat не идут |
| заявка | сервер | `/supervisor/execute` → арбитр. Супервизор ждёт арбитр до 0,3 с, узел консоли ждёт супервизор до 0,8 с. Команда выполняется вне цикла приёма кадров сеанса: ping в это время обрабатывается |
| выдан | арбитр | публикует `/avatar/state` сразу, не на тике 1 Гц; сервер рассылает `STATE_UPDATE`; запросившему — `JSON_EVENT{type:"supervisor_state", state}` |
| руль наш | клиент | увидел себя в `STATE_UPDATE` → `ARM`, twist 30 Гц и heartbeat 10 Гц. Руль без heartbeat живёт 0,5 с |
| отказ | сервер | `ERROR{FLOOR_HELD}`, `message` — причина: `held_by_other; held_by=<client_id>`, `arbiter_timeout`, `supervisor_service_timeout:acquire_floor` и т. п. Клиент снимает взвод и пишет причину на плитке; «руль у другого» — только при `held_by_other` |
| служба не видна | сервер | узел перед вызовом спрашивает у ROS, видна ли ему `/supervisor/execute` (`Client.service_is_ready()`). Не видна — запрос не уходит, отказ сразу, без ожидания 0,8 с: причина `supervisor_service_unavailable:acquire_floor`, на плитке «руль недоступен». То же для `avatar_release_floor` и `SET_MODE`. Раз в секунду узел кладёт итог той же проверки в `robot_status.supervisor_service` (§4) — мостик показывает «НЕТ СЛУЖБЫ» до первой заявки, а не после неё (issue #5817) |
| нет ответа | клиент | 1,5 с без подтверждения → взвод снимается, на плитке «робот не ответил» |
| DISARM | клиент | клик по взведённому стику: нулевой twist, затем `JSON_CMD{cmd:"avatar_release_floor", kind:"teleop"}` |
| руль снят | сервер | прежнему держателю `JSON_EVENT{floor_lost}`, затем всем `STATE_UPDATE`. Клиент снимает взвод и пишет на плитке причину: «руль снят: нет связи» — если в `last_event` состояния стоит новое `dead_man_trip` с его `client_id` (сторож арбитра 0,5 с не получал heartbeat); «руль забрал другой» — если у руля новый держатель; иначе «руль снят роботом» (причины клиент не знает и не выдумывает). После разрыва связи взвод тоже снят — «связь прервалась», руль берут заново |

Пояснение на плитке идёт в две строки по 11 знаков кеглем 21 dmm (норма текста — от 20) и держится 5 с; все
пояснения клиента собраны в `ARM_NOTES` (`state/supervisor_state.ts`), тест сверяет, что каждое укладывается.

Замер на стенде 12.12.2026 (арбитр и узел консоли — родной образ на katana, супервизор — образ робота под
эмуляцией; шесть заявок с разной фазой внутри секунды арбитра): ответ на заявку через 66–211 мс, «руль наш»
у клиента через 43–211 мс, руль держится под heartbeat, после прекращения heartbeat снимается через 0,58–0,69 с.

Замер на роботе 12.12.2026 (образы `dev-b8462e5`, клиент с ПК, шесть заявок): ответ через 86–142 мс, «руль наш»
через 85–141 мс, после прекращения heartbeat руль снимается через 0,60–0,66 с; через консоль площадки на katana —
ответ через 22–37 мс. В настоящем шлеме не измерено.

### 5.3. Консоль площадки: арбитр молчит (#5621)

Консоль на площадке (ADR-0178) слышит арбитр робота только через линк шлюза. Её стек включает срок свежести снимка
арбитра: параметр узла `arbiter_state_max_age_s`, переменная `QUEST_ARBITER_STATE_MAX_AGE_S` в
`docker/site/compose.site.yaml`, 3,5 с. У консоли на роботе срок равен 0 — выключен, и всё в этом разделе к ней
не относится: арбитр работает на той же плате.

Снимок арбитра (`/avatar/state`) идёт раз в секунду и сразу при каждом изменении. Если снимков нет дольше срока,
арбитр «молчит», и руль неизвестен — что бы ни говорил последний снимок.

| Случай | Сервер | Клиент |
|---|---|---|
| вход, арбитр молчит (или снимков не было вовсе) | `WELCOME{teleop_floor_held_by: null, arbiter_silent: true}`. Записи руля в узле нет: вошедший сеанс руль не получает | руль неизвестен: клик стика взвод не ставит, на плитке «робот не отвечает»; в таблице статуса строка тревоги «Робот не отвечает — руль недоступен», режим и руль — `?` |
| арбитр замолчал посреди сеанса | держателю по последнему снимку — `JSON_EVENT{floor_lost, reason: "arbiter_silent"}`, в `cmd_vel_quest` — один нулевой twist; затем всем сеансам `JSON_EVENT{arbiter_silent}`. Keep-alive `STATE_UPDATE` прекращается: устаревший снимок не рассылается | взвод снят, плитка `DISARM` / «робот не отвечает»; twist и heartbeat не идут; таблица статуса показывает «неизвестно» (до #5844 — и пульт «РЕЖИМЫ») |
| команда движения, пока арбитр молчит | twist, heartbeat и `nav_goal` роботу не передаются; на twist и heartbeat ответа нет, на `nav_goal` — `nav_goal_nack{reason: "floor_held"}` | — |
| заявка на руль, пока арбитр молчит | отказ сразу: `ERROR{FLOOR_HELD, "arbiter_silent"}`, супервизор не вызывается | «робот не отвечает» |
| арбитр снова слышен | первый же снимок рассылается как `STATE_UPDATE`; повторного `floor_lost` нет | тревога гаснет, руль и режим — по состоянию; руль берут заново кликом стика |

Шлюз руля у консоли площадки пропускает twist, heartbeat и `nav_goal` только от сеанса, который свежий снимок арбитра
называет держателем. На отброшенный twist консоль площадки ошибкой `FLOOR_HELD` не отвечает (консоль на роботе
отвечает, §8): чей руль, клиент узнаёт от арбитра — `floor_lost`, `STATE_UPDATE`, `arbiter_silent`. Отброшенные
команды — те, что были в пути, когда руль ушёл; ошибка пришла бы после этих событий и дописала на плитку второе,
менее точное пояснение.

Что это меняет и чего не меняет:

- Робот останавливается сам и от консоли не зависит: сторож арбитра снимает руль через 0,5 с без heartbeat, вход
  `quest` в `twist_mux` гаснет через 0,5 с без команд (ADR-0178 §2.3). Срок свежести — только о том, что видит и
  может оператор: до #5621 плитка оставалась `ARM`, а о потере робота говорило одно замершее видео.
- Причину молчания консоль не знает — линк до робота или сам арбитр — и не называет: «робот не отвечает».
- В журнале узла: `quest: арбитр молчит N с (срок 3.5 с)…`, `quest: арбитр снова слышен после N с молчания…`, а при
  закрытии каждого сеанса — `quest: снимки арбитра с прошлой такой записи: промежутков N, наибольший X с`. По
  наибольшему промежутку виден запас срока: шлюз при заторе теряет публикации в сторону площадки
  (`qos.network`, режим `drop`), и одиночный пропущенный снимок молчанием считаться не должен.

## 6. `JSON_EVENT` — server → client (control/notification)

```json
{ "type": "voice_mode_ack", "mode": "stt_llm", "ts_ms": 1234567890 }
{ "type": "safety_stop",    "reason": "controller_b" | "client_lost", "ts_ms": 1234567890 }
{ "type": "robot_alert",    "active": true, "code": "BATTERY_LOW", "level": "warn",  "args": {"pct": 12},          "ts_ms": 1234567890 }
{ "type": "robot_alert",    "active": false, "code": "BATTERY_LOW", "level": "info", "args": {},                 "ts_ms": 1234567890 }
{ "type": "robot_alert",    "active": true, "code": "WIFI_WEAK",    "level": "warn",  "args": {"rssi_dbm": -78},   "ts_ms": 1234567890 }
{ "type": "robot_alert",    "active": true, "code": "ROBOT_STUCK",  "level": "error", "args": {"cmd_linear":0.5, "cmd_angular":0.0, "odom_motion_s":4.2}, "ts_ms": 1234567890 }
{ "type": "subscribe_ack",  "topic": "camera_rear", "stream_id": 0x1001, "quality": "med", "max_hz": 5.0, "max_width": 800 }  // max_hz — только если лимит действует (§4.1), max_width — только если кадр уменьшается (§4.2)
{ "type": "subscribe_nack", "topic": "camera_front", "reason": "no_source" }  // у потока нет источника на этой консоли (#5752): кадров не будет, клиент повторно не просит до нового соединения
{ "type": "heartbeat",      "ts_ms": 1234567890 }   // каждые 200 мс, см. §7
{ "type": "voice_state",    "state": "speaking", "ts_ms": 1234567890, "utterance_id": "..." }
// state ∈ "idle"|"listening"|"thinking"|"speaking"|"denied".
// Опциональные поля:
//   holder_id — FloorHolder.label() держателя floor'а
//               (формат "<client_id>:<session_id_short>"); присутствует в
//               listening/speaking/denied, отсутствует в idle.
//   detail    — человеко-читаемая подсказка для UI. Для state="denied"
//               всегда имеет формат "busy: <holder_id>".
// Семантика (см. issue #1912, G8/G19, rob_box_quest/server/voice_floor.py):
//   idle      → floor свободен (никто не говорит).
//   listening → клиент-держатель нажал PTT (push-to-talk активен).
//   speaking  → робот озвучивает ответ (TTS фаза).
//   thinking  → LLM обрабатывает (между STT и TTS).
//   denied    → второй клиент попытался PTT, пока floor занят;
//               отправляется ТОЛЬКО requester-у (не broadcast).
{ "type": "stream_list",    "items": [{"topic": "camera_rear", "kind": "camera", "has_source": true}], "ts_ms": 1234567890 }  // has_source (#5752): есть ли у потока источник на этой консоли; нет поля — консоль старая
{ "type": "stream_select_ack", "topic": "camera_oak_color", "stream_id": null, "kind": "camera_direct", "ts_ms": 1234567890 }
{ "type": "voice_listen_ack", "active": true, "ts_ms": 1234567890 }
{ "type": "voice_pipeline_ack", "llm_enabled": true, "preset": "translate", "language": "en", "ts_ms": 1234567890 }
{ "type": "voice_pipeline_nack", "preset": "bad", "language": "en", "reason": "invalid_voice_pipeline_preset: 'bad'", "ts_ms": 1234567890 }
{ "type": "ping",           "ts_ms": 1234567890, "nonce": "..." }   // см. §7
{ "type": "pong",           "ts_ms": 1234567890, "nonce": "..." }
{ "type": "voice_list",     "voices": [...], "ts_ms": 1234567890 }     // §4.1
{ "type": "voice_list",     "voices": [], "active_provider": "", "active_voice": "", "error": "tts_unreachable", "ts_ms": 1234567890 } // списка нет не из-за провайдера (#5831)
{ "type": "voice_set_ack",  "voice_id": "alena", "preset": "friendly", "ts_ms": 1234567890 } // §4.3
{ "type": "voice_set_nack", "voice_id": "alena", "reason": "voice_unavailable", "ts_ms": 1234567890 }
{ "type": "preview_voice_audio", "request_id": "...", "format": "opus", "content_type": "audio/ogg", "seq": 0, "total": 1, "ts_ms": 1234567890 } // §4.2
{ "type": "preview_voice_done",  "request_id": "...", "ts_ms": 1234567890 }
{ "type": "preview_voice_error", "request_id": "...", "reason": "tts_timeout", "ts_ms": 1234567890 }

// AV-19: арбитр называл держателем teleop_floor нашу сессию и перестал
// (dead-man 500 мс, FSM-переход, отпускание, руль отдан другому).
// Клиент обязан мгновенно перестать слать twist (teleop_fsm.setHasFloor(false)).
// Событие приходит ДО STATE_UPDATE с новым состоянием: чей руль теперь, говорит он (§5.2).
// При входе событие не шлётся: запись руля в узле при HELLO потерей не считается (#5594).
{ "type": "floor_lost",     "floor": "teleop"|"voice", "reason": "avatar_supervisor_released_or_replaced", "ts_ms": 1234567890 }

// #5621, только консоль площадки: снимков арбитра нет дольше срока свежести (§5.3). Всем сеансам, один раз на
// молчание; держатель руля перед этим получает floor_lost с reason "arbiter_silent". Руль неизвестен, пока не
// придёт STATE_UPDATE — он и есть знак, что арбитр снова слышен; отдельного события о возвращении нет.
{ "type": "arbiter_silent", "silent_ms": 3600, "ts_ms": 1234567890 }

// issue #3151: nav-цель. ack/nack/cancel_ack — только запросившей сессии;
// nav_status — broadcast всем (все операторы видят пин и статус).
{ "type": "nav_goal_ack",   "seq": 3, "ts_ms": 1234567890 }   // ушла в Nav2, НЕ «Nav2 принял»
{ "type": "nav_goal_nack",  "seq": 3, "reason": "bad_payload"|"bad_frame"|"floor_held"|"emergency_active"|"nav2_unavailable", "ts_ms": 1234567890 }
{ "type": "nav_status",     "state": "accepted"|"rejected"|"active"|"succeeded"|"aborted"|"canceled",
                            "seq": 3, "x": 4.2, "y": -1.5, "yaw": 1.57, "distance_remaining": 2.8, "reason": "...", "ts_ms": 1234567890 }
// active — feedback NavigateToPose, ≤ 2 Гц; distance_remaining — только если
// Nav2 его прислал. rejected/succeeded/aborted/canceled — терминальные,
// после них сервер шлёт пустой nav_path.
// succeeded — только если робот у цели (#5741). Nav2 отвечает SUCCEEDED и цели, чей follow_path отменили
// извне, — в метрах от точки. Сервер сверяет: поза из последней обратной связи цели (current_pose в map),
// нет её — из /rtabmap/localization_pose не старше 3 с. Дальше 1 м от цели — aborted с
// reason "far_from_goal" и distance_remaining (сколько до цели); на мостике — «НЕ ДОЕХАЛ: 5.4 м».
// Свежей позы нет — сверять не с чем, остаётся succeeded.
// Прочие reason у aborted: "nav2_timeout" (15 с без вестей от Nav2), "result_failed: …" и причина самого
// Nav2 — "nav2_error_…". Nav2 1.5 (Lyrical) кладёт в итог цели error_code; сервер называет его именем константы
// установленного nav2_msgs: "nav2_error_planner_no_valid_path", "nav2_error_controller_failed_to_make_progress",
// "nav2_error_navigator_tf_error". Код, который ставит не сервер Nav2, а узел дерева, идёт без источника
// ("nav2_error_goal_rejected"), код без имени — числом ("nav2_error_4242"). Сообщение Nav2 (error_msg) — в
// журнале узла консоли. На мостике — «СДАЛСЯ: нет пути», «СДАЛСЯ: застрял». У Nav2 Humble итог цели пуст:
// reason у такого aborted нет, как и раньше.
{ "type": "nav_cancel_ack", "had_goal": true, "stop_sent": true, "ts_ms": 1234567890 }
// had_goal — была ли живая цель самой консоли; stop_sent — ушёл ли общий «стой» роботу (хоть одной дорогой, §5).

// issue #6302: докстанция. ack/nack/cancel_ack — только запросившей сессии; dock_status — broadcast всем.
{ "type": "dock_ack",        "seq": 5, "action": "dock", "ts_ms": 1234567890 }   // ушло в сервер стыковки, НЕ «стыкуемся»
{ "type": "dock_nack",       "seq": 5, "reason": "bad_payload"|"floor_held"|"emergency_active"|"dock_unavailable"|"dock_busy", "ts_ms": 1234567890 }
{ "type": "dock_status",     "state": "accepted"|"rejected"|"active"|"succeeded"|"aborted"|"canceled",
                             "seq": 5, "action": "dock"|"undock", "step": "controlling", "retries": 1, "elapsed_s": 12.5,
                             "reason": "...", "ts_ms": 1234567890 }
// active — обратная связь DockRobot, ≤ 2 Гц: step — шаг (DockRobot.Feedback.state по имени константы строчными:
// nav_to_staging_pose, initial_perception, controlling, wait_for_charge, retry), retries — повторов, elapsed_s —
// сколько идёт стыковка. У съезда обратной связи нет. Подъезд к точке ожидания — обычная цель Nav2: в это время
// сервер стыковки молчит.
// reason у aborted — код итога по имени константы установленного nav2_msgs строчными: "dock_not_in_db",
// "dock_not_valid", "failed_to_stage", "failed_to_detect_dock", "failed_to_control", "failed_to_charge", "timeout",
// "unknown"; код без имени — "dock_error_<код>". "dock_timeout" — консоль сама закрыла стыковку: сервер молчит дольше
// 150 с (съезд — 60 с). rejected — "dock_rejected". Сообщение сервера (error_msg) — в журнале узла консоли.
{ "type": "dock_cancel_ack", "had_goal": true, "ts_ms": 1234567890 }

// issue #5698: сохранённые точки навигации активной карты реестра — broadcast всем: при изменении
// и раз в 5 с (вошедший позже получает список не дольше чем через 5 с). Источник — тема робота
// /navigation/waypoints (std_msgs/String, JSON, «защёлкнутая»). Координаты в map, yaw — курс прибытия.
// Пустой список: у реестра нет активной карты или тема молчит дольше 20 с. Пока тема не приходила ни разу,
// события нет. Точек не больше 200, имя не длиннее 48 знаков.
{ "type": "nav_waypoints", "map": "этаж полный",
  "points": [ { "name": "холл", "x": 0.75, "y": 0.28, "yaw": 2.62 } ], "ts_ms": 1234567890 }

// issue #5895: экран «ГОЛОВА» — что в голове у робота. Событие хода из темы робота /dialog/mind (std_msgs/String,
// JSON; издают dialog_node — личность и avatar_supervisor — ТАРС), broadcast всем. Узел консоли пропускает только
// имена тулов и коды причин (core/mind_feed.py): параметров тулов и текста ошибок нет; text есть только у
// сказанного вслух (heard, user, speech, chain), до 300 знаков. kind: heard | user | command | action | speech | turn | chain;
// неизвестный kind узел не пересылает. t — время робота, с. seq растёт, пока жив узел консоли: меньший seq —
// узел перезапущен. Больше 20 событий в секунду не рассылается.
{ "type": "mind_event", "seq": 17, "agent": "personality", "turn": "1fe9e2130048", "kind": "action", "text": "",
  "t": 1797353563.8, "data": { "tool": "navigate_to_waypoint", "status": "start" }, "ts_ms": 1234567890 }
// Тул встречи с человеком (find_person, approach_person, follow_person) несёт ещё label — имя, к кому он (до 60 знаков,
// как подпись шага вереницы): по нему карточка «ПЕРЕД РОБОТОМ» знает адресата и без вереницы (#5767). У прочих тулов
// label узел не пересылает. Так же label у этих тулов в acting доски задач (mind_tasks, тема /dialog/tasks).
// Итог разворота к людям (face_group, ядро 0.7.183, #6348) несёт group { seen, expected } — сколько людей в группе
// гостей и сколько ждали (expected: null — не ждали): «поворот к людям — 1 из 2». Целые, иначе узел отбрасывает поле.
// Решение с выступлением (kind command, ядро 0.7.187) несёт perform — вид кодом: song | rap | tale | poem; выступления
// нет — поля нет. Мостик пишет «выступление: песня» в «РЕШИЛ» и в «ДЕЛАЕТ» (выступление — не тул: событий action у
// него нет). Пример data: { "valid": true, "provider": "deepseek", "tools": [], "perform": "song" }.
{ "type": "mind_event", "seq": 18, "agent": "personality", "turn": "0dbcced1193e", "kind": "action", "text": "",
  "t": 1797595184.2, "data": { "tool": "find_person", "status": "start", "cls": "action.motion",
  "label": "Пётр Сергеевич" }, "ts_ms": 1234567890 }
// Вереница (kind chain, ядро 0.7.77): data.phase plan (task, steps — подписи шагов: имена точек или тулов),
// step (n, tool, place, status), end (statuses, stopped, timed_out); text — фраза плана или итога вслух.
// Цель маршрута (#6270, ядро 0.7.163–0.7.177: «продай пять газет»): goal { kind: sell | give | ask, target, item, done }
// у plan (done — счёт к началу вереницы, у хода «куда ещё» — счёт прежней), у новой фазы goal (новый счёт) и у end;
// handed: true у end вереницы, отдавшей цель ходу «куда ещё» (реплика user с source: goal). Статусы шага: goal_met —
// остановку не поехал, цель уже выполнена; goal_more — дорога обратно ушла новой веренице. С 0.7.177 statuses у end —
// по порядку плана, goal_met на своих местах. Узел пропускает goal только своими полями (вид — код, числа — целые,
// item — подпись до 60 знаков); негодная цель отбрасывается целиком. На «ГОЛОВЕ» — «ЦЕЛЬ · продано 2 из 5 (газета)».
{ "type": "mind_event", "seq": 31, "agent": "personality", "turn": "5c1d9e0a7b22", "kind": "chain", "text": "",
  "t": 1797670812.4, "data": { "phase": "goal", "goal": { "kind": "sell", "target": 5, "item": "газета", "done": 2 } },
  "ts_ms": 1234567890 }
// Новый сеанс у узла — всем уходят последние 30 событий одним сообщением; у кого они уже есть, тот пропускает
// снимок по seq.
{ "type": "mind_snapshot", "seq": 17, "events": [ /* mind_event … */ ], "ts_ms": 1234567890 }
// Доска задач (#5895, тема робота /dialog/tasks, защёлкнутая): что личность делает сейчас — маршрут и действия в работе,
// возраст вместо времени робота. У маршрута с целью — goal со счётом (#6301): шлем, открытый посреди маршрута, видит
// цель сразу, а не со следующей продажей.
{ "type": "mind_tasks", "agent": "personality",
  "route": { "task": "route", "steps": ["столовая", "аудитория 101", "холл"], "statuses": ["done"], "age_s": 95.0,
             "goal": { "kind": "sell", "target": 3, "item": "газета", "done": 1 } },
  "acting": [ { "tool": "navigate_to_waypoint", "cls": "action.motion", "age_s": 12.0 } ], "ts_ms": 1234567890 }

// issue #5888: метки потолка — раскладка (тема робота /ceiling_tags/layout, «защёлкнутая», кадр map) и номера тех, что
// потолочная камера видит сейчас (/ceiling_tags/seen), одним событием, broadcast всем: при изменении и раз в 5 с
// (видимые — не чаще 5 раз в секунду). Пока ни одна тема не приходила — события нет. Видимые молчат дольше 4 с — seen
// пустой; раскладка молчит дольше 20 с — tags пустой. Меток не больше 400. На мостике — квадраты на полу и на плане
// этажа, видимые — ромбом.
{ "type": "ceiling_tags", "tags": [ { "id": 100, "x": 0.0, "y": 0.5, "yaw": 1.571 } ], "seen": [100],
  "size": 0.119, "source": "sim", "ts_ms": 1234567890 }

// issue #5473: мебель и стены карты (ADR-0169). Узел консоли (core/map_items.py) сжимает тему робота /map_layer/items
// («защёлкнутая», кадр map) до того, что рисует план, и шлёт broadcast всем: при перемене и раз в 5 с. Слой карты
// молчит — события нет; пропавших предметов (gone) в событии нет. name — «диван Барсик», а клички нет — «диван»;
// width — ширина, м (0 — неизвестна); stale — робот проезжал мимо и на месте его не нашёл; walls — концы стен
// [x1, y1, x2, y2], м. Не больше 200 предметов и 400 стен. На планах этажа — в шлеме и на пульте ?desk=1 — предмет
// рисуется кругом своей ширины, stale — прерывистым; на пульте их прячет кнопка «Мебель».
{ "type": "map_items", "items": [ { "name": "диван Барсик", "x": 1.234, "y": -2.0, "width": 1.6, "stale": false } ],
  "walls": [ [0.0, 0.5, 4.25, 0.5] ], "ts_ms": 1234567890 }

// issue #6158: панель «НАБЛЮДЕНИЕ» — итог «понаблюдай» из темы робота /perception/observe/result (std_msgs/String,
// JSON; издаёт observe_node на Vision), broadcast всем. Узел консоли пропускает поля по белому списку
// (core/observe_feed.py): пути файлов на роботе не пересылаются, вместо ролика — признак video. answer: yes | no |
// unclear (null у отказа); reason — код отказа (busy, privacy_mode, camera_silent, vlm_unavailable, vlm_budget, …);
// id — имя папки архива наблюдения (null, если до архива не дошло); question до 200 знаков, evidence до 400.
{ "type": "observe_result", "id": "20261217T211300Z_washroom", "ok": true, "reason": "",
  "question": "Курит ли человек?", "answer": "yes", "at_s": 6.0, "evidence": "У лица дым, в руке сигарета.",
  "frames": 16, "batches": 2, "video": true, "ts_ms": 1234567890 }
// Решающая мозаика того же наблюдения из /perception/observe/mosaic (sensor_msgs/CompressedImage, header.frame_id —
// id): JPEG до 160 КБ base64, broadcast всем. Может прийти раньше итога.
{ "type": "observe_mosaic", "id": "20261217T211300Z_washroom", "jpeg_b64": "/9j/…", "ts_ms": 1234567890 }
// Новый сеанс у узла — всем уходят последние 5 итогов (от старых к новым) и последняя мозаика; наблюдений не было —
// события нет.
{ "type": "observe_snapshot", "results": [ /* observe_result … */ ],
  "mosaic": { "id": "20261217T211300Z_washroom", "jpeg_b64": "/9j/…" }, "ts_ms": 1234567890 }

// issue #6949: панель «КОД» — живой код трека, который играет робот. Узел консоли (core/music_code_feed.py) сводит
// карточку /voice/music/code (std_msgs/String, JSON v1, «защёлкнутая») со снимком плеера /voice/music/state: карточка
// верна, пока играет её track. Broadcast всем: старт трека, каждая смена вариации, конец (playing:false). Новый сеанс у
// узла — всем уходит то, что верно сейчас, в том числе playing:false. lines — до 60 строк по 120 знаков; changed —
// номера строк с нуля, переписанных последней сменой; section — часть формы, как её зовёт робот (drop~2 — второй круг),
// или null; set — диджей-сет или null; title — имя сета с номером трека или заказ словами, может быть пустым.
{ "type": "music_code", "playing": true, "set": "set14725", "track": "set14725:01:A:4ad4a752", "section": "drop",
  "lines": ["Clock.bpm = 102", "p1 >> jbass(offbeat, amp=0.20)"], "changed": [1],
  "title": "ночной город · трек 1 из 6", "ts_ms": 1234567890 }
{ "type": "music_code", "playing": false, "ts_ms": 1234567890 }

// ADR-0178 §4 (Э2) — «замок HIL»: робот на стенде, колёса стоят, руль и цели идут в симулятор. Узел сима
// (clock_relay) публикует /hil/state (std_msgs/String, JSON v1) раз в 2 с, пока стенд включён; узел консоли
// (core/hil_state.py) шлёт событие на каждое такое сообщение и одно on:false, когда тема замолчала дольше 6 с или
// пришло on:false. world — имя мира SDF или файла, rtf — сим-секунд за секунду стены (может не быть). В бою темы нет —
// и события нет. На мостике — ячейка «РОБОТ: СТЕНД HIL», на пульте — строка в шапке.
{ "type": "hil_state", "on": true, "world": "building_recess", "since": 1797550000.0, "rtf": 0.91,
  "ts_ms": 1234567890 }

// «ГОЛОВА» — куда робот едет на самом деле: цель Nav2 от любого источника (диалог, скрипт, тул, мостик). Узел консоли
// (core/nav_activity.py) читает /navigate_to_pose/_action/status (защёлкнутая), _action/feedback и конец /plan;
// событие — при смене цели, пока цель в работе — раз в секунду, и одно active:false, когда целей не осталось. target —
// имя точки реестра не дальше 0,75 м от конца пути (иначе null), x/y — конец пути в map, distance_m и recoveries — из
// обратной связи Nav2 не старше 5 с (distance_m новой цели — после её пути /plan или через 5 с от начала: первая обратная
// связь считает остаток по прошлому пути; 0 — «пути нет», во время выручки, — не пишется), age_s — сколько цель идёт. source: "console" — цель дала сама консоль (план
// мостика, руль автопилоту: идентификатор цели Nav2 = цель Nav2GoalBridge); у чужой цели поля нет. Полей без источника
// в событии нет.
{ "type": "nav_activity", "active": true, "target": "холл", "x": 0.1, "y": 0.0, "distance_m": 4.2,
  "recoveries": 0, "age_s": 35.0, "source": "console", "ts_ms": 1234567890 }
{ "type": "nav_activity", "active": false, "ts_ms": 1234567890 }
```

`robot_alert` codes (Phase 1): `BATTERY_LOW (<20%)`, `WIFI_WEAK (<-75 dBm)`,
`ROBOT_STUCK (3 с нет cmd_vel)`, `OVER_TEMP`. Phase 3 — `KIDNAPPED` (twist_mux
рапорт о внезапном отсутствии contact с роботом), `LIDAR_TIMEOUT`.

`WIFI_WEAK` — о сигнале машины, где работает узел (`robot_status.wifi_rssi`). У консоли площадки источник
выключен, и алёрт не поднимается: сигнал площадки — не сигнал робота (issue #5768). О линке до робота мостику
говорят `robot_status.robot_age_ms` и событие `arbiter_silent` (§5.3).

**Edge semantics (AV-26 / R7, реализовано в `streams/alerts.py` +
QuestNode alert timer 1 Гц):**

- `active: true` — алёрт только что поднялся (или повторно подтверждён,
  гистерезис ещё не сработал). `level ∈ {warn, error}`.
- `active: false` — алёрт снят (порог + гистерезис + выдержка отпустили).
  `level` всегда `"info"`, `args` остаются для аудита. `code` совпадает
  с тем, что был в `active:true` — клиент матчит по коду.
- Сервер шлёт событие **только на изменении** (60 одинаковых тиков → 1
  событие; исчезновение алёрта — отдельное событие `active:false`).
- **Гистерезис**: алёрт снимается только когда условие прошло через
  порог с запасом (5% для батареи, 5 dBm для Wi-Fi). Без этого на
  границе порога было бы мигание 1 Гц.
- **Выдержка 10 с**: `BATTERY_LOW` / `WIFI_WEAK` не поднимаются
  мгновенно — только если условие держится непрерывно 10 с. `ROBOT_STUCK`
  выдержкой не ограничен: `stuck_timeout_s = 3 с` уже играет её роль.
- **Отсутствие источника** (`battery_pct = -1`, `wifi_rssi = 0`,
  `/odom` не приходил): алёрт НЕ выдумываем — клиент видит «—» в
  status HUD. Принцип из `streams/battery.py` (честный FAIL лучше
  красивого PASS): см. ADR-0018.

**Пороги (ROS-параметры QuestNode; порог заряда дублирует
`webxr_client/src/scene/status_cells.ts` — по нему красится ячейка «ЗАРЯД»):**

| Параметр | Дефолт | Где дублируется |
|---|---|---|
| `alert_battery_low_pct` | `20` | `status_cells.ts` `BATTERY_LOW_PCT = 20` |
| `alert_battery_hysteresis_pct` | `5` | (только сервер) |
| `alert_wifi_weak_dbm` | `-75` | (только сервер; ячейки Wi-Fi в таблице мостика нет, issue #5768) |
| `alert_wifi_hysteresis_dbm` | `5` | (только сервер) |
| `alert_stuck_timeout_s` | `3.0` | (только сервер) |
| `alert_stuck_cmd_eps` | `0.05` | (только сервер) |
| `alert_hold_ms` | `10000` | (только сервер) |

Дефолт порога заряда совпадает со значением в `status_cells.ts`, чтобы клиент и
сервер не разъехались на «свежке» с пустыми параметрами ноды; совпадение держит
тест `test_default_thresholds_match_status_hud_constants` (`test/unit/streams/test_alerts.py`).

## 7. Heartbeat, latency, reconnect

- **Server → client heartbeat:** каждые 200 мс `JSON_EVENT{type: "heartbeat",
  ts_ms: <server_time>}`. Клиент, не получивший 3 подряд (600 мс) → UI
  показывает «CONNECTION LOST», стик подсвечивается красным, grip
  автоматически отпускается (dead-man fail-safe). По коду это сторож приёма
  клиента (`RX_WATCHDOG_MS` 0,6 с + интервал ping, итого 0,8 с без единого
  кадра от сервера): сокет брошен, взвод снят, в шлеме строка «нет связи».
  От порога сторожа сеанса этот срок не зависит и вместе с ним не менялся
  (issue #5579): он про то, сколько оператор может вести робота вслепую.
- **Client → server ping:** раз в 200 мс клиент шлёт `JSON_CMD{cmd: "ping",
  ts_ms}`; сервер отвечает `JSON_EVENT{type: "pong", ts_ms, server_ts_ms}`,
  по эху своего `ts_ms` клиент считает RTT и показывает его в HUD.
  `JSON_EVENT{type: "ping"}` от старых клиентов сервер принимает так же.
- **Сторож сеанса (сервер):** ping нет дольше 1,5 с (`WATCHDOG_TIMEOUT_S`,
  `server/session.py`) → сервер закрывает сокет кодом 4002
  `watchdog_timeout`. Порог — решение владельца от 14.12.2026 (issue #5579);
  до этого был 0,6 с, и заминка точки доступа площадки (0,5–0,8 с) рвала
  сеанс. **На остановку робота под рулём порог не влияет:** без команд
  `teleop_twist` узел гасит руль через 0,5 с (`DEADMAN_TIMEOUT_S`,
  `core/teleop.py`), вход `quest` в `twist_mux` гаснет через 0,5 с, руль у
  арбитра слетает по его сторожу heartbeat (0,5 с).
  Тишину всех клиентов разом замечает сторож моста
  (`core/safety.py`, срок тот же, проверка таймером узла раз в 0,1 с).
  **Робота он останавливает, только если консоль им управляла**
  (`server/client_silence.py`, issue #5642): от клиента в последние 2,9 с
  (порог сторожа + 1,4 с запаса) шли
  команды `teleop_twist` с зажатым dead-man, либо руль у арбитра числится за
  сеансом консоли, либо жива цель Nav2, поставленная из консоли, либо идёт
  стыковка или съезд со станции из консоли (issue #6302). Тогда —
  нулевая команда в `cmd_vel_emergency`, блокировка руля до нового HELLO и
  отмена своей цели и стыковки (цель Nav2, поставленная с мостика, при настоящем обрыве
  связи живёт 1,5 с вместо прежних 0,6 с). Сеанс, который только смотрел, робота не трогает:
  иначе заминка связи у зрителя ставит автономную поездку (стенд HIL
  13.12.2026: 0,6 с стоянки посреди цели Nav2). Сторож моста проверяет чаще
  сторожа сеанса (тот — раз в 0,3 с), поэтому при срабатывании он сам
  закрывает сеансы молчащих клиентов тем же кодом 4002
  (`close_sessions_on_client_silence`) — и оператора, и зрителя: иначе
  после тишины чуть дольше порога оператор оставался подключён с
  заблокированным рулём. Таймер ping и команды руля живут в главном потоке
  клиента: пауза потока дольше 0,5 с — остановка робота под рулём, дольше
  порога сторожа — ещё и разрыв (issue #5579).
- **Журнал сеанса (сервер, issue #5579).** Вход оператора —
  `quest: WELCOME session_id=… client=… caps=… build=…`; `build` — имя сборки
  страницы (`?` — страница его не назвала), у страницы, открытой до замены
  консоли, к нему дописано «страница устарела: консоль отдаёт …» (§11.4).
  Закрытие — одна строка:
  `quest: session closed session_id=… reason=… ws_code=… client=… lived=…s
  pings=… max_ping_gap=…s silent=…s loop_lag_max=…s`.
  `reason`: `watchdog`, `auth_fail`, `goodbye`, `error` либо
  `connection_closed` (сокет закрыл клиент или оборвалась сеть).
  `max_ping_gap` — самая долгая тишина между ping за сеанс: насколько
  близко к порогу сторожа он жил. `loop_lag_max` — самое большое опоздание
  таймера сторожа: если оно сравнимо с порогом, молчал не клиент — был
  занят цикл событий сервера, и ping лежал в буфере. Срабатывание сторожа —
  строка WARNING `quest: watchdog trip …` с теми же числами. Строки
  `logging` пакета выводит в журнал контейнера `rob_box_quest/log_setup.py`.
- **Сводка клиента (issues #5539, #5579).** Раз в 10 с клиент шлёт
  `JSON_CMD{cmd: "client_report"}` — то, что видно только из шлема: кадры,
  заливки текстур, паузу таймера ping. Сервер пишет одну строку в журнал
  узла и ничего не отвечает; роботу отчёт не уходит, сторожей не кормит.
  Принимается не чаще раза в 5 с на сеанс (`server/client_report.py`),
  лишние отбрасываются молча; отчёт с полями не по каталогу — строка WARNING
  `quest: client_report rejected …`. Окно без кадров (шлем снят, вкладка
  скрыта) клиент не отправляет. Строка:
  `quest: client_report session_id=… xr=1 window=10.0s frames=720 fps=72.0
  frame_ms=13.9/14.1/27.8 long=3 stray=0 render_ms=3.1/4.6/9.9 uploads=233
  late=0 upload_mb=12.4 worst_mb=3.7 ping_timer_gap=212ms
  server_ping_gap=680ms rtt_ms=4/11 xr_rate=72 foveation=1.00 fb=3616x1920
  visibility=visible heap_mb=143`.
  `frame_ms` и `render_ms` — медиана/95-й процентиль/худшее за окно:
  промежуток между кадрами и время `renderer.render()` (только процессор;
  работу GPU и компоновщика шлема браузер не отдаёт). `long` — кадров,
  пришедших позже полутора периодов дисплея. `stray` — вызовов отрисовки в
  сеансе XR вне кадра XR: должно быть 0, ненулевое — сцену рисует ещё и
  оконный цикл, в буфер шлема и не вовремя. `late` — заливок текстур
  посреди отрисовки: должно быть 0, ненулевое — причина ряби (#5539).
  `ping_timer_gap` — самая долгая пауза таймера ping по часам клиента,
  `server_ping_gap` — самая долгая тишина между ping по часам сервера за то
  же окно: близки — молчал главный поток клиента, у сервера заметно больше —
  ping задержала сеть (#5579). Хвост строки (`rtt_ms`, `xr_rate`,
  `foveation`, `fb`, `visibility`, `heap_mb`) есть, только если клиент эти
  значения знает: вне VR и в браузере без `performance.memory` их нет.
  В самом конце — `errors` (ошибок страницы за окно: исключения, отклонённые
  промисы, сбои шагов цикла ввода; должно быть 0) и `reconnects` (входов
  заново с загрузки страницы), issue #5672; сами ошибки — в строках
  `client_journal`. Клиент прежней сборки этих полей не шлёт.
  Последним — `programs` (issue #5805): сколько программ шейдеров собрано у
  рендерера к концу окна. После первых секунд сеанса число должно стоять;
  выросло от одной сводки к другой — в этом окне программа собиралась
  посреди сеанса, в кадре, и `frame_ms` того же окна показывает цену.
- **Журнал страницы (issue #5672).** «Чёрный ящик» клиента: смены состояния
  соединения с временем открытия сокета, назначенные попытки входа, ошибки
  страницы, начало, конец и видимость сеанса XR, загрузка и закрытие
  страницы. Записи лежат в `localStorage` шлема (последние 120) и уходят
  командой `JSON_CMD{cmd: "client_journal", entries: [...]}` при WELCOME и
  раз в 10 с, до 30 записей в команде. Поэтому записи о времени без связи и
  о прошлой загрузке страницы (оператор перезагрузил её, потому что «всё
  замерло») приходят со следующим сеансом. Сервер пишет каждую запись
  строкой и ничего не отвечает; роботу записи не уходят, сторожей не
  кормят (`server/client_journal.py`):
  `quest: client_journal session_id=… | 2026-12-13T11:04:37.912Z b3 связь:
  reconnecting`. Время ставит клиент, `b3` — номер загрузки страницы,
  `×90` в конце — запись повторилась подряд 90 раз. Управляющие знаки в
  записи сервер заменяет пробелами, запись длиннее 240 знаков обрезает,
  команду с более чем 40 записями отклоняет (`client_journal rejected …`),
  от одного сеанса пишет не больше 240 строк в минуту.
  Запись о входе заново несёт три числа на момент, когда страница решила
  входить (issue #5708): `вход заново: watchdog trip (no RX) (attempt 1, next
  1000ms; приём 812 мс назад, ping тикал 12 мс назад, шаг ping до 204 мс)`.
  Таймер ping тикал ровно, а приёма не было — пауза в сети. Шаг ping такой
  же, как давность приёма, — стоял поток страницы. Шаг считается по
  последним 16 тикам (около трёх секунд); следующие попытки того же обрыва
  числа не повторяют.
  Запись о плохом окне (issue #5977): в окне сводки, где долгих кадров
  не меньше 10, клиент пишет одну строку, например `долгие кадры 13/875;
  заливки 185, 232.5 МБ; заливка ≤3.3 мс ×0; до кадра ≤5.9 мс; разбор
  ≤56.5 мс (map) Σ271.3; задачи>50 мс: 1 ≤56.0: video:rear 99/142.6,
  video:ceiling 39/47.9 +10`. «Заливки» — число и объём заливок текстур за
  окно; «заливка ≤ мс ×N» — самый долгий сброс очереди заливок и сколько
  кадров заливали дольше 4 мс; «до кадра» — самая долгая работа кадра до
  `renderer.render()`; «разбор» — самый долгий разбор кадра сервера, чей он
  (топик потока или тип события, `Connection.takeMessageTiming`) и сумма за
  окно; «задачи» — длинные задачи главного потока дольше 50 мс (браузер их
  не считает — поля нет). Дальше — источники заливок: имя текстуры,
  заливок/мегабайт, сколько влезет в запись (`diag/upload_sources.ts`).
  Спокойное окно строки не даёт.
- **Reconnect strategy:** клиент при разрыве пытается переподключиться
  exponential backoff (1 с → 30 с). При успехе — `HELLO` с тем же PIN
  (PIN ротируется только при перезапуске контейнера, не при разрыве).
  Попытка назначается раньше, чем о разрыве узнаёт код мостика, и от его
  сбоев не зависит (`wire/connection.ts`, issue #5672).
- **Сроки клиента (issue #5672).** На открытие сокета — 10 с
  (`CONNECT_TIMEOUT_MS`): DNS, TCP, TLS, апгрейд. Сторож тишины клиента
  (0,6 с + интервал ping без единого кадра от сервера → сокет брошен,
  переподключение) заводится только после открытия сокета. Раньше он шёл с
  момента создания сокета, и вход дольше 0,8 с клиент обрывал сам.
- **Без связи команды не уходят (issue #5672).** `Connection.send`
  возвращает `false`, когда сокет не открыт (ещё открывается, уже
  закрывается, переподключение), а не бросает исключение; мостик шлёт
  команды только через `sendCmd`. Взвод стика при разрыве снимается, руль
  после входа берут заново (AV-19).
- **Что оператор видит в шлеме (issue #5672).** Строка `RECONNECTING…` и
  оверлей ошибки живут в DOM и в сеансе immersive-vr не видны. В шлеме
  разрыв — красная строка тревоги на полосе статуса: «Нет связи с консолью —
  вхожу заново: N с, попытка K» (обновляется дважды в секунду) и долгий
  толчок контроллера стика. После входа — жёлтая строка на 6 с: «Связь
  вернулась — разрыв длился N с». Лучи и кнопки при разрыве живут: циклы
  ввода назначают следующий кадр до своих шагов, а шаг с исключением
  пропускается (`diag/loop_guard.ts`).

## 8. Error codes (`ERROR`-frame)

| Code | Когда | Что клиент делает |
|---|---|---|
| `AUTH_FAIL` | Неверный PIN | показать «Wrong PIN, ask operator for current one» |
| `BAD_PAYLOAD` | payload не парсится / не проходит schema | drop frame, лог в UI-console |
| `RATE_LIMIT` | teleop_twist чаще 30 Hz | drop frame, throttle на клиенте |
| `TOPIC_UNKNOWN` | subscribe на topic, которого нет в registry | показать «Topic not available» |
| `TOPIC_NOT_AVAILABLE_YET` | source-данные ещё не пришли (lidar не запущен) | автоматический retry через 1 с |
| `INTERNAL` | неожиданная ошибка сервера | UI показывает «Server error, reconnect» |
| `PROTOCOL_VERSION` | subprotocol не совпадает с поддерживаемой версией (см. §11) | close socket, UI «Update client» |
| `FLOOR_HELD` | `0x31 ACQUIRE_FLOOR` / `supervisor_acquire_floor` — запрошенный floor уже держит другой `client_id`; или `0x32 RELEASE_FLOOR` для floor-а, который клиент не держит. **AV-19**: также шлётся при `teleop_twist` без своего `teleop_floor` (`require_teleop_floor=true`), rate-limited ≤ 1 Гц. | показать «Floor held by another operator» (см. ADR-0028 §4.2 transfer-протокол) или тост «возьми руль» (AV-19) |
| `MODE_CONFLICT` | `0x30 SET_MODE` / `supervisor_set_mode` — FSМ супервизора отклонила переход | показать «Mode not allowed now» |

## 9. Rate limits (Phase 1)

| Frame | Max rate | Action on overflow |
|---|---|---|
| `teleop_twist` | 30 Hz (per client) | drop + `ERROR{RATE_LIMIT}` |
| `teleop_heartbeat` | 10 Hz (per client, AV-19) | клиент сам throttle'ит через `teleop_fsm.heartbeatCmd`; relay 1:1 |
| `voice_ptt_start` / `voice_ptt_stop` | edge-triggered, max 2 start/s | drop |
| `voice_mode` | 1 per 5 s | drop |
| `set_voice` (AV-27, `voice_id`) | 1 per 2 s | `voice_set_nack{reason: "rate_limited"}` |
| `set_voice` (AV-28, `preset`/`language`) | 1 per 0.5 s, **свой слот** | `voice_set_nack{reason: "rate_limited"}` |
| `list_voices` | 1 per 10 s | ответ из кэша (не drop) |
| `preview_voice` | 1 per 5 s, max 3 concurrent `request_id` | drop |
| `stop_emergency` | 1 per 100 ms | drop |
| `ping` | 1 per 5 s | drop |

Server-side enforcement — token bucket per client; reset при reconnect.

Два уточнения к таблице (обе строки — исправление живого бага, из-за
которого оператор терял выбор молча):

- **AV-27 и AV-28 не делят слот.** Обе фичи ездят одним `cmd: set_voice`,
  но это разные действия: выбор голоса у TTS-провайдера и выбор
  стиля/языка (SetParameters на `dialogue_node`). На общем слоте выбрать
  стиль в панели пайплайна и через секунду применить голос в picker'е
  было нельзя — второй запрос пропадал.
- **Молчаливого дропа у voice-команд нет.** На превышение уходит
  `voice_set_nack{reason: "rate_limited"}`, и UI откатывает оптимистичную
  подсветку. `list_voices` вообще не дропается: он читает локальный кэш,
  а без ответа TTS picker навсегда остаётся в `loading…`.

## 10. Пример полного handshake (Phase 1, MVP)

```
[t=0]      client → server   HELLO  {client_version: "0.1.0", capabilities: ["webxr"], session_pin: "123456"}
[t=10ms]   server → client   WELCOME  {server_version: "0.1.0", session_id: "...", robot_status: {battery_pct: 87, mode: "idle"}}
[t=15ms]   client → server   SUBSCRIBE  {topic: "camera_rear", quality: "med"}
[t=16ms]   server → client   subscribe_ack  {topic: "camera_rear", stream_id: 0x1001, quality: "med"}
[t=16ms]   client → server   SUBSCRIBE  {topic: "lidar_2d"}
[t=17ms]   server → client   subscribe_ack  {topic: "lidar_2d", stream_id: 0x1101}
[t=17ms]   client → server   SUBSCRIBE  {topic: "robot_status"}
[t=18ms]   server → client   subscribe_ack  {topic: "robot_status", stream_id: 0x1201}
[t=33ms]  server → client   BINARY_FRAME  stream_id=0x1001  [H.264 NAL: SPS]
[t=33ms]  server → client   BINARY_FRAME  stream_id=0x1001  [H.264 NAL: PPS]
[t=66ms]  server → client   BINARY_FRAME  stream_id=0x1001  [H.264 NAL: IDR]
[t=99ms]  server → client   BINARY_FRAME  stream_id=0x1001  [H.264 NAL: non-IDR]
...
[t=100ms]  client → server   JSON_CMD  {cmd: "teleop_twist", linear: {x: 0.5}, angular: {z: 0.0}, deadman: true, seq: 1}
[t=200ms]  server → client   heartbeat  {ts_ms: ...}
[t=200ms]  client → server   JSON_CMD  {cmd: "teleop_twist", linear: {x: 0.5}, angular: {z: 0.0}, deadman: true, seq: 2}
...
[t=5000ms] client → server   JSON_EVENT  {type: "ping", nonce: "abc"}
[t=5003ms] server → client   JSON_EVENT  {type: "pong", nonce: "abc"}
```

## 11. Совместимость и версионирование

- `server_version` / `client_version` — semver.
- Negotiation: если `client_version > server_version` (major mismatch) →
  close с `ERROR{PROTOCOL_VERSION}`.
- Если `client_version < server_version` (minor mismatch) → `WELCOME`
  с предупреждением; несовместимые поля просто игнорируются клиентом.
- Любое изменение **формата payload** = major bump → новый subprotocol,
  Caddy маршрутизирует на другой endpoint.

### 11.1. Subprotocol-уровни

| Subprotocol | Поколение клиента | Обязательные frame-типы | Эндпоинт |
|---|---|---|---|
| `robbox-quest-v1` | Phase 1 (Quest → `rob_box_quest`) | `0x01`..`0x20`, `0xFF`, `0x10`–`0x12` | `wss://<vision-pi>:8443/quest` |
| `robbox-quest-v2` | Phase 2 (Quest → `avatar_supervisor`) | `0x01`..`0x20`, `0xFF`, `0x30`–`0x33` | тот же endpoint, маршрутизация по `subprotocol` |

**Negotiation (aiohttp, при WS-handshake):** сервер объявляет оба subprotocol
через `WebSocketResponse(protocols=("robbox-quest-v2", "robbox-quest-v1"))`.
aiohttp выбирает первый совпавший из объявленных клиентом. Клиент без
`Sec-WebSocket-Protocol` — сервер fallback на v2 (первый в списке) для новых
сессий, но рекомендуется явно объявлять — иначе `Sec-WebSocket-Protocol`-aware
инфраструктура может ругаться. См. реализацию — `SUPPORTED_SUBPROTOCOLS_V2`
в `server/session.py`.

**Backward-compat:** при `subprotocol = "robbox-quest-v1"` сервер (Phase 2 build)
отвечает `ERROR{PROTOCOL_VERSION}` и **немедленно закрывает сокет** при попытке
v1-клиента отправить `0x30`/`0x31`/`0x32` (supervisor-команды); v1-сессии НЕ
получают `0x33 STATE_UPDATE` ни в ответ на команды, ни в keep-alive 1 Hz
(см. §11.2 для деталей по выбранному поведению). v1 клиент не понимает
`0x30`–`0x33`, а v2-сессия требует supervisor-aware flow. Клиент обязан быть
перекомпилирован с флагом `--subprotocol=v2` перед подключением к Phase 2
серверу.

**Forward-compat:** v2 сервер также принимает `subprotocol = "robbox-quest-v1"`
*только* в режиме `monitor` (ADR-0028 §4.5) — read-only наблюдение за
камерами/лидаром/роботом; supervisor-команды (`0x30`–`0x33`, §5.1) молча
игнорируются с лог-записью `client_id=... subprotocol=v1 ignored supervisor
frame 0x3X`. Это нужно для поэтапного rollout: сначала деплоим supervisor в
`monitor`, потом обновляем Quest-клиент.

Изменение семантики существующего frame-типа = bump subprotocol (v3+).
Новое поле в payload — без bump-а (клиент игнорирует неизвестные поля).

### 11.2. Поведение v1 vs v2 для supervisor-frame-ов (AV-16, #1908)

Карточка AV-16 закрывает отсутствующую реализацию клиентского supervisor API
в `rob_box_quest`. Конкретный поведенческий контракт:

| Действие клиента | v1-сессия | v2-сессия |
|---|---|---|
| `0x30 SET_MODE` (msgpack) | `ERROR{PROTOCOL_VERSION}` + close | `Bridge.supervisor_set_mode` → `STATE_UPDATE` (msgpack) при `applied=true`, `ERROR{MODE_CONFLICT}` иначе |
| `0x31 ACQUIRE_FLOOR` (msgpack) | `ERROR{PROTOCOL_VERSION}` + close | `Bridge.supervisor_acquire_floor` → `STATE_UPDATE` при `granted=true`, `ERROR{FLOOR_HELD}` (с `held_by` в message) иначе |
| `0x32 RELEASE_FLOOR` (msgpack) | `ERROR{PROTOCOL_VERSION}` + close | `Bridge.supervisor_release_floor` → `STATE_UPDATE` при `applied=true`, `ERROR{FLOOR_HELD}` (с `held_by`) иначе |
| `0x33 STATE_UPDATE` (от клиента) | — `STATE_UPDATE` только server→client | — `STATE_UPDATE` только server→client |
| сервер шлёт `0x33 STATE_UPDATE` | не отправляется (§11.2 per-row) | broadcast на каждое изменение `/avatar/state` + keep-alive 1 Hz (§3 строка 66) |
| `JSON_CMD{supervisor_set_mode}` etc. (§5.1) | `ERROR{PROTOCOL_VERSION}` | `JSON_EVENT{type:supervisor_state, state, ts_ms}` |

**Почему `ERROR`, а не молча игнорировать.** Альтернативой была бы «молча
проглатывать 0x31 на v1-сессии с лог-записью `subprotocol=v1 ignored`. Это тот
же механизм, что прятал баги в AV-14 («клиент шлёт лишнее — сервер молча ест»),
поэтому v1-клиент СРАЗУ получит явный сигнал обновиться через
`ERROR{PROTOCOL_VERSION}`. См. §8 коды ошибок.

**`client_id` — серверный, не client-supplied.** Все supervisor-вызовы (`0x30..0x32`,
JSON-эквиваленты) получают `client_id = "quest:<session_id>"`, сформированный
сервером в момент HELLO. Значение `client_id` из payload-а **игнорируется**, при
несовпадении пишется WARNING в лог. Защита от Telegram-spoofing: клиент НЕ
должен иметь возможность представиться чужим `client_id`.

**Service-call timeouts.** `Bridge.supervisor_*` вызывает ROS-сервисы через
`asyncio.run_coroutine_threadsafe(call_async, ros_loop)` с timeout 50 мс.
«Зависший» supervisor degradation на `INTERNAL` (`applied=False/reason=
supervisor_service_timeout`), НЕ блокирует event-loop aiohttp (acceptance
критерий карточки). Если сервис вообще не задеплоен — fallback
`service_unavailable` с `applied=False`.

### 11.3. Эволюция полей в Phase 2.1+

На subprotocol `robbox-quest-v1` поверх Phase 1.0 контракта добавились
новые команды и события **без bump-а subprotocol** (naming evolution):

| Было (Phase 1.0) | Стало (Phase 2.1+) | Когда |
|---|---|---|
| `voice_ptt {state: "start"\|"stop"}` | `voice_ptt_start` / `voice_ptt_stop` + `mode` (`radio`\|`robot_voice`) | Aug 2026 |
| — | `voice_mode {mode: "ttts_proxy"\|...}` | Перед `voice_ptt_start{robot_voice}` (ADR-0028 §5) |
| — | `set_voice {voice_id, preset?}` / `voice_set_ack` / `voice_set_nack` | Phase 2 §4.3 |
| — | `list_voices` / `voice_list` | Phase 2 §4.1 |
| — | `preview_voice {voice_id, text, request_id}` / `preview_voice_audio` / `preview_voice_done` / `preview_voice_error` | Phase 2 §4.2 |
| — | `stream_select {topic}` / `stream_select_ack` | Phase 2 R10 |
| — | `voice_listen_start` / `voice_listen_stop` / `voice_listen_ack` | ADR-0071 |
| — | `voice_pipeline` / `voice_pipeline_ack` / `voice_pipeline_nack` | AV-28, шаг 4б |

Старые клиенты (Phase 1.0), присылающие `voice_ptt {state:"start"}`,
будут проигнорированы сервером Phase 2.1+ (warning в логе, голосовой
канал не открывается). Совместимости со старым форматом нет — это
**breaking change в семантике** (но не в формате subprotocol-уровня,
поэтому v1 сохранён).

### 11.4. Сборка клиента: какая страница открыта (issue #5721)

Страница мостика в шлеме живёт сутками, консоль за это время меняют. `client_version` у всех страниц один
(`0.1.0`), поэтому у каждой сборки клиента есть **имя** — отпечаток её файлов.

- **Откуда имя.** `vite build` считает sha256 по содержимому всех файлов сборки (чанки и ассеты бандла, `public/`,
  сам `index.html`), берёт первые 12 hex-знаков и пишет в `index.html`:
  `<meta name="rob-box-build" content="f4b1b6e6a675" />` (`webxr_client/scripts/build_fingerprint.ts`). Время и git
  в отпечаток не входят: тот же клиент в новом образе получает то же имя. В режиме разработки (`vite`) имя — `dev`.
- **Страница** читает имя из своего документа, пишет в журнал страницы (`сборка страницы: …`) и называет в
  `HELLO.build`.
- **Узел** при старте читает имя из `index.html` каталога статики (`/srv/quest_static`, другой каталог —
  `QUEST_STATIC_DIR`), пишет его в журнал (`Сборка клиента в статике: …`) и называет в `WELCOME.client_build`.
- **Сверка.** Оба имени известны, ни одно не `dev`, и они разные — страница открыта до замены консоли и устарела.
  Узел дописывает это в строку `WELCOME` журнала, страница показывает в таблице статуса ячейку `СБОРКА  старая` и
  пишет запись в журнал.
- **Перезагрузка (issue #5735, решение владельца 14.12.2026).** Устаревшая страница перезагружается сама, когда
  оператор не смотрит: режим ожидания (§4.1, шлем снят или вкладка в фоне дольше 15 с), связь с консолью есть, стик
  не взведён. Перед этим она запрашивает свой адрес мимо кэша и перезагружается, только увидев в ответе ту сборку,
  которую назвала консоль: если консоль страницу не отдаёт, в шлеме осталась бы страница ошибки браузера. На одну
  сборку консоли — одна перезагрузка (отметка в `sessionStorage`). Надетый шлем страницу не перезагружает: оператор
  видит ячейку, перезагрузка случится, когда он снимет шлем. После перезагрузки открыта форма PIN. В журнале
  страницы — `страница перезагружается: … консоль отдаёт сборку … (открыта …)` либо причина отказа
  (`перезагрузка отложена: …`); до журнала узла записи доходят со следующим входом (`state/stale_reload.ts`).
- **Совместимость.** Оба поля необязательные. Имя — до 32 знаков из `[0-9A-Za-z._-]`; всё остальное обе стороны
  читают как «имени нет» и ни с чем не сравнивают. Старая страница имени не шлёт (`build=?` в журнале), старый
  узел его не называет — ячейки нет.

## 12. Что НЕ в Phase 1 (out of scope для дизайна, отложено)

- mTLS / OAuth / TOTP (Phase 3, см. ADR-0027 §6 Q3).
- Multi-user arbitration (Phase 3, ADR-0027 §6 Q2). Phase 2 закрывает
  Quest vs Telegram через supervisor (ADR-0028).
- 3D-pointcloud streaming на 30 Hz (Phase 3, лень клиента + bandwidth).
- Hand-tracking pinch-grab для AR-объектов (Phase 2 опц., ADR-0027 §6 Q5).
- Spatial audio с HRTF (Phase 3, ADR-0027 §6 Q6).
- Replay/logging — записи сессий для отладки (Phase 3).

**Команды, намеренно не реализованные на 2026-09-08** (владелец контракта:
architect, issue #2196):

- `ui_button` — Phase 2 / R14, ожидает решения по Q11 в ADR-0027.
- `admin_logs` / `admin_logs_stop` — Phase 2 / R14, ожидают решения по Q11.
- `set_panel_topic` — Phase 2 / R10; заменена реализованной
  `stream_select`, отдельная панельная маршрутизация отложена.

Клиент не должен отправлять эти команды как часть текущего wire-протокола.

## 13. Amendment history

| Дата | Amendment | Изменение |
|---|---|---|
| 2026-09-08 | ADR-0082 / issue #2196 | Снят статус frozen; удалены неподтверждённые команды из реализованного API; добавлены `voice_pipeline`, `voice_listen_*`, `stream_select` и их события; `deadman`/`seq` и `BINARY_FRAME` описаны по фактическому поведению кода. Владелец: architect. |
| 2026-09-28 | issue #3151 (Captain Bridge волна 2) | Добавлены стрим `nav_path` (0x1104, `/plan`), команды `nav_goal` / `nav_cancel` (→ Nav2 `navigate_to_pose`), события `nav_goal_ack` / `nav_goal_nack` / `nav_status` / `nav_cancel_ack`. |
| 2026-12-12 | issue #5579 | §7 приведён к коду: ping клиента — `JSON_CMD{cmd: "ping"}` раз в 200 мс (было «раз в 5 с»), описаны сторож сеанса (0,6 с, код 4002) и журнал сеанса (`quest: session closed … reason=…`). Поведение протокола не менялось. |
| 2026-12-12 | issue #5579 | §7: срабатывание сторожа моста закрывает сеансы молчащих клиентов кодом 4002 — раньше тишину 0,6–0,9 с сторож сеанса мог пропустить, и сеанс оставался с заблокированным рулём. Пороги не менялись. |
| 2026-12-13 | issues #5539, #5579 | Команда `client_report`: сводка клиента об отрисовке и связи за 10 с (кадры, заливки текстур, пауза таймера ping, RTT, параметры сеанса XR) — строкой в журнал узла (§5, §7). Ответа нет; на руль, сторожей и робота не влияет. |
| 2026-12-13 | issue #5621 | Консоль площадки и молчащий арбитр: `WELCOME.arbiter_silent`, событие `arbiter_silent`, причина `arbiter_silent` в `floor_lost` и `ERROR{FLOOR_HELD}`, новый §5.3. У консоли на роботе поведение не менялось (срок свежести 0). |
| 2026-12-13 | issue #5634 | §5: описано, что узел публикует в `cmd_vel_quest`: после срока dead-man — 0,3 с нулей и тишина. Раньше нули шли всё время, пока открыт сеанс, и вход `quest` в `twist_mux` глушил Nav2. Протокол не менялся. |
| 2026-12-13 | issue #5642 | §7: сторож моста даёт аварийный стоп (`cmd_vel_emergency`, блокировка руля, отмена своей цели), только если консоль управляла роботом — шли команды телеопа, руль у арбитра за сеансом консоли или жива цель из консоли. Тишина сеанса без руля робота больше не останавливает; сеанс закрывается как раньше. Пороги не менялись. |
| 2026-12-13 | issue #5672 | Команда `client_journal`: журнал страницы клиента (состояния соединения, ошибки, сеанс XR) — строками в журнал узла, в том числе о времени без связи и о прошлой загрузке страницы (§5, §7). В `client_report` необязательные `errors` и `reconnects`. §7: сроки клиента на вход и что оператор видит в шлеме при разрыве. Ответов нет; на руль, сторожей и робота не влияет. |
| 2026-12-13 | issue #5660 | Слои местной навигации на полу мостика: стримы `costmap_local` (0x1105, `/local_costmap/costmap`) и `nav_local_path` (0x1106, `/local_plan`) — в кадре `odom` с позой робота в нём. `nav_path` клиент теперь рисует для любой цели Nav2. На панели «ПОТОКИ» `robot_status` и `voice_state` стали служебными (подписаны всегда, строк нет). Существующие форматы не менялись. |
| 2026-12-13 | issue #5698 | Событие `nav_waypoints`: сохранённые точки навигации активной карты реестра (имя, поза в `map`) из темы робота `/navigation/waypoints` — для меток на карте мостика (§6). Команд и ответов нет; на руль, цели и робота не влияет. |
| 2026-12-13 | issue #5708 | Журнал страницы: в записи «вход заново» — давность последнего приёма, давность тика таймера ping и наибольший шаг таймера за последние секунды (§7). По ним пауза страницы отличима от паузы сети. Протокол не менялся. |
| 2026-12-14 | issue #5718 | Ожидание клиента: оператор не смотрит дольше 15 с (шлем снят, вкладка в фоне) — клиент отписывается от всех потоков, кроме служебных, и подписывается заново при возврате (§4.1). Протокол не менялся: те же `SUBSCRIBE` / `UNSUBSCRIBE`. |
| 2026-12-14 | issue #5721 | Имя сборки клиента: `HELLO.build` и `WELCOME.client_build` (оба необязательные), `build=…` в строке `WELCOME` журнала узла, новый §11.4. По ним видно, какая сборка страницы открыта в шлеме и что она устарела после замены консоли. |
| 2026-12-14 | issue #5579 | Порог сторожа сеанса и сторожа моста на сервере: 0,6 → 1,5 с (решение владельца 14.12.2026). Сроки, которые останавливают робота под рулём (dead-man телеопа, `twist_mux`, сторож руля арбитра — по 0,5 с), и сторож приёма клиента (0,6 с + интервал ping) не менялись. Память «консоль управляла роботом» считается от порога: 2,0 → 2,9 с. Формат протокола не менялся. |
| 2026-12-14 | issue #5735 | §11.4: устаревшая страница перезагружается сама, пока оператор не смотрит, — после проверки, что консоль уже отдаёт названную сборку. Протокол не менялся. |
| 2026-12-14 | issue #5741 | `nav_status`: ответ Nav2 SUCCEEDED становится `succeeded`, только если робот не дальше 1 м от цели; иначе — `aborted` с `reason: "far_from_goal"` и расстоянием до цели в `distance_remaining` (§6). Набор полей события не менялся. |
| 2026-12-14 | issue #5750 | Мостик больше не шлёт `stream_list` и `stream_select`: меню выбора потока у видеопанели убрано (§5, примечание у `stream_list`). Команды в протоколе остаются. |
| 2026-12-14 | issue #5768 | `robot_status`: новое необязательное поле `robot_age_ms` — возраст одометрии робота у узла консоли (§4); в таблице §4 названы все поля payload, включая `battery_v`. Уточнено, что `wifi_rssi` — сигнал машины узла, а не робота: стек площадки источник выключает (`wifi_iface: none`), `WIFI_WEAK` там не поднимается (§6). Порог Wi-Fi на клиенте больше не дублируется. |
| 2026-12-14 | issue #5788 | `SUBSCRIBE.max_width`: сервер уменьшает кадр камеры под размер панели на экране клиента, `subscribe_ack.max_width` — действующий размер (§4.2). Поля нет — кадр как есть, как раньше. |
| 2026-12-14 | issue #5766 | §5: цель NAV с плана этажа на экране-стене — тот же `nav_goal`; курс сохранённой точки берётся из `nav_waypoints`, ограничения 20 м у плана нет. Протокол не менялся. §4.2: цена уменьшения кадра приведена к журналу консоли в работе (640×360 — 2,7–6,7 мс для камеры стенда, 11,8 мс для камеры робота); прежние 2,1 и 5,2 мс были замером в цикле без пауз. |
| 2026-12-15 | issue #5817 | `robot_status`: новое необязательное поле `supervisor_service` (`ok` / `missing` / `unknown`) — видна ли узлу консоли служба `/supervisor/execute` (§4). Заявка в невидимую службу отклоняется сразу с причиной `supervisor_service_unavailable:<имя>`, без ожидания 0,8 с (§5.2). Формат остальных полей и команд не менялся. |
| 2026-12-15 | issue #5805 | `client_report`: новое необязательное поле `programs` — число программ шейдеров у рендерера клиента к концу окна; в строке журнала узла оно последним (`programs=24`). Остальные поля и команды не менялись. |
| 2026-12-15 | issue #5831 | `voice_list`: новое необязательное поле `error` (`tts_unreachable`) — списка голосов нет не из-за провайдера: робот его не прислал или издатель темы пропал (§5). Узел консоли отдаёт список, пока у `/voice/tts/voices` виден издатель; срок годности `voices_cache_ttl_sec` считается с пропажи издателя, а не с получения списка, 0 — без срока. Остальные поля и команды не менялись. |
| 2026-12-15 | issue #5895 | События `mind_event` и `mind_snapshot`: ход робота из темы `/dialog/mind` (услышал, кому, решил, делает, сказал, итог) для экрана «ГОЛОВА» на крыле ТАРС 1 (§6). Только имена тулов и коды причин. Команд и ответов нет; на руль, цели и робота не влияет. |
| 2026-12-15 | issue #5752 | `subscribe_nack{reason:"no_source"}`: узел отказывает в подписке на поток, у которого на этой консоли нет источника (`camera_front`, `camera_oak_color` без depthai, `lidar_3d`, `person_detections`), вместо `subscribe_ack` без кадров. В строках `stream_list` новое необязательное поле `has_source`. Прочие подписки не менялись. |
| 2026-12-15 | issue #5888 | Событие `ceiling_tags`: метки потолка (раскладка в `map` из `/ceiling_tags/layout` и видимые сейчас из `/ceiling_tags/seen`) для пола и плана этажа мостика (§6). Команд и ответов нет; на руль, цели и робота не влияет. |
| 2026-12-17 | issue #6103 | `face_list`: фильтр `candidates` — группы похожих лиц по всей базе у владельца лиц (вкладка «КАНДИДАТЫ» экрана «ЛИЦА»); в строках необязательные `group`, `similarity`, `same_name`, в событии — `groups` (каталог ядра 0.7.119). Остальные фильтры и `face_merge` не менялись. |
| 2026-12-17 | issue #5767 | `person_detections`: у узнанного лица новое необязательное поле `pid` — id человека в базе лиц (`embedding_id`); по нему мостик показывает карточку «кто перед роботом» и спрашивает снимок (`face_photo` полным id) и список (`face_list`) прежними командами. Остальные поля и команды не менялись. |
| 2026-12-18 | issue #6158 | События `observe_result`, `observe_mosaic` и `observe_snapshot`: итог «понаблюдай» и решающая мозаика кадров с робота (`/perception/observe/result`, `/perception/observe/mosaic`) для панели «НАБЛЮДЕНИЕ» на крыле ТАРС 2 (§6). Команд и ответов нет; на руль, цели и робота не влияет. |
| 2026-12-18 | ADR-0178 §4 | Событие `hil_state`: «замок HIL» — робот на стенде (тема `/hil/state` узла сима), на мостике ячейка «РОБОТ: СТЕНД HIL» (§6). Команд и ответов нет; на руль, цели и робота не влияет. |
| 2026-12-18 | замечание владельца | Событие `nav_activity`: куда робот едет на самом деле — цель Nav2 от любого источника (`/navigate_to_pose/_action/status`, `_action/feedback`, конец `/plan`), строка «ИСПОЛНЯЕТСЯ» на «ГОЛОВЕ» (§6). Команд нет. |
| 2026-12-18 | разбор записи шлема (bridgeqa) | `nav_activity`: необязательное `source: "console"` — цель дала сама консоль; на «ГОЛОВЕ» строка «ИСПОЛНЯЕТСЯ» кончается «с пульта» / «от диалога» / «не от диалога». Команд нет. |
| 2026-12-18 | issue #5767 | `mind_event` вида `action` и `acting` в `mind_tasks`: у тулов встречи с человеком — `label` (имя, к кому тул). Только у `find_person`, `approach_person`, `follow_person`; у прочих тулов поле отбрасывается. |
| 2026-12-18 | issue #6221 | Шлем в ожидании дольше ~35 с при невзведённом стике закрывает сокет сам (`close(1000, "standby")`) и входит заново, когда оператор вернулся (§4.1). Пульт `?desk=1` так не делает. Кадры и команды не менялись. |
| 2026-12-18 | issue #6221 | Плоская страница в шлеме, которую не трогали 5 мин (`FLAT_IDLE_MS`), — тоже ожидание: браузер Quest не прячет её, когда шлем засыпает (§4.1). Пульт `?desk=1` этого правила не знает. Кадры и команды не менялись. |
| 2026-12-20 | эпик #6302 (Lyrical) | `nav_status{state:"aborted"}`: причина отказа от самого Nav2 — `reason: "nav2_error_<источник>_<константа>"` из `error_code` итога цели (Nav2 1.5: планировщик не нашёл пути, контроллер не видит хода, нет TF…), имена — из констант установленного `nav2_msgs` (§6). У Nav2 Humble итог пуст, причины нет, как раньше. На мостике у причин навигатора, планировщика и контроллера русский текст; `nav2_timeout` теперь «Nav2 молчит». Набор полей события не менялся. |
| 2026-12-20 | эпик #6302 (Lyrical) | `robot_status`: новое необязательное поле `type_mismatch_count` — сколько тем и служб узел консоли и робот не слышат друг у друга из-за разных версий сообщения (§4). Больше нуля — на мостике ячейка «ВЕРСИИ: разные: N». Имена — по-прежнему в `/healthz` узла и в журнале. Остальные поля не менялись. |
| 2026-12-20 | issue #6302 | Докстанция с мостика: команды `dock` {`seq`, `action`: `dock` или `undock`} и `dock_cancel` (→ opennav_docking `dock_robot` / `undock_robot`), события `dock_ack` / `dock_nack` / `dock_status` / `dock_cancel_ack` (§5, §6); каталог моста — ядро `v0.7.192`. Сторож моста считает идущую стыковку «консоль управляла роботом» (§7). Прежние форматы не менялись. |
| 2026-12-21 | issue #6302 | `robot_status`: новое необязательное поле `dock_service` — виден ли узлу сервер стыковки робота (§4); плитка «СТАНЦИЯ» гасит кнопки, пока его нет. Прежние форматы не менялись. |
| 2026-12-23 | issue #6949 | Событие `music_code`: живой код трека, который играет робот (`/voice/music/code` и `/voice/music/state`), для панели «КОД» на крыле ТАРС 2 (§6). Команд и ответов нет; на руль, цели и робота не влияет. |
| 2026-12-23 | общий «СТОП» | `stop_emergency` и `nav_cancel` останавливают робота, кто бы его ни вёл: кроме цели консоли — поездку от голоса, ТАРС, Telegram, поиска, «за мной» (§5). В `nav_cancel_ack` новое необязательное поле `stop_sent`. Сторож молчания (§7) по-прежнему снимает только цели консоли. |
| 2026-12-26 | issue #5473 | Событие `map_items`: мебель и стены карты (слой карты робота, `/map_layer/items`, ADR-0169) для плана этажа в шлеме и на пульте `?desk=1` (§6). Команд и ответов нет; на руль, цели и робота не влияет. |
