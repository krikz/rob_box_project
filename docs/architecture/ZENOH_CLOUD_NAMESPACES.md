# Zenoh: Облачное подключение и конфигурация Namespace

## 📋 Содержание
- [Обзор](#обзор)
- [Состояние на 23.12.2026: облака нет, вне робота — площадка](#состояние-на-23122026-облака-нет-вне-робота--площадка)
- [Облако: откуда оно берёт данные робота](#облако-откуда-оно-берёт-данные-робота)
- [Функция Zenoh Namespace](#функция-zenoh-namespace)
- [Текущая реализация](#текущая-реализация)
- [Детали конфигурации](#детали-конфигурации)
- [Как это работает](#как-это-работает)
- [Тестирование и валидация](#тестирование-и-валидация)
- [Устранение неполадок](#устранение-неполадок)

---

## Обзор

Этот документ объясняет, как темы робота Rob Box получают префикс **namespace** Zenoh, что из них видно вне робота и откуда будет брать данные облако.

### Ключевые концепции

1. **Zenoh Namespace**: Префикс, автоматически добавляемый ко всем ключевым выражениям (топикам)
2. **Robot ID**: Уникальный идентификатор каждого робота (например, `RBXU100001`)
3. **Шлюз**: отдельный роутер Zenoh на Main Pi с белым списком. За пределы робота данные уходят только через него
4. **Изоляция топиков**: Топики каждого робота имеют префикс `robots/{ROBOT_ID}/`

---

## Состояние на 23.12.2026: облака нет, вне робота — площадка

Облачного роутера нет. Роутер Main Pi наружу не подключается: адрес несуществующего облака из его окружения убран
23.12.2026 (#3672). Вместо него стоит закрытый порт петли `tcp/127.0.0.1:1` — скрипту старта нужен хотя бы один
адрес. Как подключать облако, когда оно появится, — в следующем разделе.

Вне робота сейчас один узел zenoh — **площадка**: katana, стек `docker/site/compose.site.yaml`, на нём Quest-консоль
(`docs/adr/0178-quest-console-as-site-service.md`). Связь:

```
робот (Main Pi)                                       площадка (katana)
  узлы ROS ──tcp──► роутер Main Pi :7447
                        ▲ tcp
                    шлюз zenoh-site-gateway ──ws, исходящее──► ворота :7448 (Caddy: только адреса роботов, иначе 403)
                    (белый список, потери при заторе)                │ ws/127.0.0.1:7450
                                                                     ▼
                                                      роутер zenoh-site-router ◄──tcp/127.0.0.1:7447── quest_node
```

- **Подключается робот.** Шлюз — отдельный роутер zenoh 1.10.2 на Main Pi, на образе роутера платы (ADR-0179)
  (`docker/main/compose.site-gateway.yaml`): `tcp` к роутеру Main Pi и исходящее `ws` к воротам площадки. Роутер
  Main Pi не меняется и не перезапускается; площадка недоступна — робот работает как без неё.
- **Правила доступа — только в шлюзе.** `default_permission: deny`; линку `tcp` (робот) разрешено всё, линку `ws`
  (площадка) — белый список `docker/main/config/site_gateway/whitelist.yaml`, конфиг шлюза из него собирает
  `scripts/quest/render_site_gateway.py`. Что и почему пропускается — ADR-0178 §2.5; потери при заторе — §2.4.
- **Роутер площадки в сеть не слушает**: `tcp/127.0.0.1:7447` — сервисам katana, `ws/127.0.0.1:7450` — шлюзам от
  ворот (`docker/site/config/zenoh_site_router.json5`). В сеть площадки открыт один порт — ворота `<адрес katana>:7448`
  (`docker/site/config/Caddyfile.gate`, список `SITE_ROBOT_ADDRS`).
- **Пространство имён — как описано ниже.** Ключ темы на проводе — `robots/<ROBOT_ID>/<домен>/<тема>/<тип>/<хеш>`;
  консоль получает пространство имён из `ROBOT_ID` стека площадки через `docker/common/scripts/ros_with_namespace.sh`.
  Строка белого списка для `/cmd_vel_quest` — `robots/*/0/cmd_vel_quest/**`.
- Контейнера `quest` на роботе больше нет (ADR-0178, ход Э3, #5848). Порядок пробы и сверки таблиц роутеров —
  `docs/runbooks/quest-site-probe.md`; замеры — ADR-0178 §7.

---

## Облако: откуда оно берёт данные робота

Решение от 23.12.2026 (#3672). Облако ещё не построено; его сеть, имена и бюджет трафика — rbt_infra ADR-0001
(D1, D5, D11).

```
робот (Main Pi)                                                  облако (узел core, только внутри оверлея)
  роутер Main Pi :7447 ◄──tcp── шлюз облака ──tcp, исходящее──► zenoh.in.robbox.tech:7447
                                (свой белый список,                хранилище: ключи поимённо,
                                 потери при заторе)                не шире белого списка
```

1. **Роутер Main Pi наружу не подключается.** Правила доступа живут в шлюзе: в роутере платы они действовали бы на все
   линки робота, а правка правил переподключала бы все его узлы (ADR-0178 §2.2). Сторож —
   `test_router_never_dials_outside_the_robot` в `tests/unit/docker/test_common_zenoh_config.py`: адрес роутера платы —
   петля или провод `10.1.1.0/24`.
2. **У облака свой шлюз** — ещё один контейнер на Main Pi: образ и сборщик конфига те же, что у шлюза площадки
   (`scripts/quest/render_site_gateway.py`), белый список отдельный. Список площадки не годится: в нём камеры, звук и
   снимки лиц. Консоли рядом с роботом они нужны, в облако им нельзя (пункт 5).
3. **Хранилище — на стороне облака, ключи поимённо.** `robots/**` нельзя и за шлюзом. Объявления подписок шлюз
   пропускает любые, белый список отсекает только сами сообщения на выходе. Поэтому широкая подписка снова потянула бы
   с Vision Pi на Main Pi сырые кадры камер — 24 МБ/с на линк (#3669).
4. **Уходит:** телеметрия, метрики и события — всегда, 50–100 кбит/с; снимки камеры и выборочные темы через
   `downsampling` — до 200 кбит/с (D11).
5. **Не уходит:** потоки камер, звук, лица и всё, что привязано к людям (D5, 152-ФЗ). Живое видео — по запросу
   оператора, мимо хранилища (D11).
6. **Приходит: пока ничего**, раздел `to_robot` в белом списке облака пуст. Команды из облака владелец разрешил (Q8),
   но их состав и правила — отдельный ADR.
7. **История на самом роботе**, если понадобится: только Main Pi, отдельный конфиг, перечисленные ключи. В общий шаблон
   `docker/common/config/zenoh_router_config.json5` `storage_manager` не возвращается — это проверяет тот же файл
   тестов.

**Приёмка при подключении облака.** На Main Pi `ss -tin` по линку с роутером Vision Pi: 10 минут до включения шлюза и
10 минут после. Поток с Vision Pi не вырос; в облако уходит не больше бюджета из пункта 4.

---

## Функция Zenoh Namespace

### Что такое Zenoh Namespace?

Из [документации Zenoh](https://github.com/eclipse-zenoh/zenoh/blob/main/DEFAULT_CONFIG.json5):

> **Префикс namespace.**
> Если указан, все исходящие ключевые выражения будут автоматически префиксированы указанной строкой,
> а все входящие ключевые выражения будут очищены от указанного префикса.
> 
> Префикс namespace должен удовлетворять всем ограничениям ключевых выражений и не может содержать символы подстановки ('*').
> 
> Namespace применяется к сессии.
> Например, если сессия имеет namespace "1", то `session.put("my/keyexpr", my_message)` поместит сообщение в `1/my/keyexpr`. То же самое применяется ко всем операциям в этой сессии.

### Как это работает

```
Без namespace:
  Публикация:  /cmd_vel       →  Zenoh:  /cmd_vel
  Подписка:    /odom          →  Zenoh:  /odom

С namespace "robots/RBXU100001":
  Публикация:  /cmd_vel       →  Zenoh:  robots/RBXU100001/cmd_vel
  Подписка:    /odom          →  Zenoh:  robots/RBXU100001/odom
  
  НО с точки зрения робота, топики по-прежнему /cmd_vel и /odom!
  Namespace прозрачен для ROS 2 нод.
```

**Преимущества:**
- ✅ Полная изоляция топиков между роботами
- ✅ Прозрачность для ROS 2 кода (изменения не требуются)
- ✅ Ключ на проводе называет робота: вне робота подписку сужают до одной темы одного робота
- ✅ Нет конфликтов с ROS_DOMAIN_ID

---

## Текущая реализация

### Конфигурация Robot ID

**Расположение:** `docker/vision/.env` и `docker/main/.env`

```bash
# Robot ID для изоляции namespace
ROBOT_ID=RBXU100001
```

**Требования к формату:**
- Только буквенно-цифровые символы
- Без спецсимволов, кроме подчёркивания
- Уникальный для каждого робота
- Рекомендуемый формат: `RBXU` + 6 цифр (например, `RBXU100001`, `RBXU100002`)

### Скрипт-обёртка для Namespace

**Расположение:** `docker/common/scripts/ros_with_namespace.sh` (общий для всех Pi, ADR-0159 В4; монтируется как `/ros_scripts`)

Этот скрипт:
1. Читает переменную окружения `ROBOT_ID`
2. Копирует базовую конфигурацию сессии в `/tmp/zenoh_session_config.json5`
3. Раскомментирует и устанавливает `namespace: "robots/{ROBOT_ID}"`
4. Устанавливает `ZENOH_SESSION_CONFIG_URI` на сгенерированную конфигурацию
5. Запускает ROS ноду

**Ключевой код:**
```bash
# Раскомментируем и заменяем namespace
sed -i "s|// namespace: \"my/namespace\"|namespace: \"robots/$ROBOT_ID\"|g" "$GENERATED_CONFIG"

# Обновляем ZENOH_SESSION_CONFIG_URI на сгенерированный файл
export ZENOH_SESSION_CONFIG_URI="$GENERATED_CONFIG"
```

### Интеграция с Docker Compose

**Расположение:** `docker/vision/docker-compose.yaml`

Все ROS сервисы используют обёртку:

```yaml
oak-d:
  environment:
    - ROBOT_ID=${ROBOT_ID}  # Для генерации namespace
  command: ["/ros_scripts/ros_with_namespace.sh", "/scripts/start_oak_d.sh"]

lslidar:
  environment:
    - ROBOT_ID=${ROBOT_ID}
  command: ["/ros_scripts/ros_with_namespace.sh", "/scripts/start_lslidar.sh"]

# ... аналогично для apriltag, led-matrix-driver, voice-assistant, perception
```

---

## Детали конфигурации

### Конфигурация роутера Vision Pi

**Расположение:** шаблон `docker/common/config/zenoh_router_config.json5`; адреса — `ZENOH_LISTEN_IP`/`ZENOH_CONNECT_ENDPOINTS` в `docker/vision/docker-compose.yaml`

```json5
{
  mode: "router",
  connect: {
    endpoints: [
      "tcp/10.1.1.10:7447"  // Подключение к роутеру Main Pi
    ],
  },
  listen: {
    endpoints: ["tcp/10.1.1.11:7447"],
  },
  scouting: {
    multicast: { enabled: false }
  }
}
```

**Назначение:** Маршрутизация топиков Vision Pi к Main Pi

### Конфигурация роутера Main Pi

**Расположение:** шаблон `docker/common/config/zenoh_router_config.json5`; адреса — `ZENOH_LISTEN_IP`/`ZENOH_CONNECT_ENDPOINTS` в `docker/main/docker-compose.yaml`

```json5
{
  mode: "router",
  connect: {
    endpoints: [
      "tcp/127.0.0.1:1"  // Ни к кому не подключается: закрытый порт петли (#3672)
    ],
  },
  listen: {
    endpoints: ["tcp/10.1.1.10:7447"],
  },
  plugins: {
    rest: {
      http_port: 8000,  // healthcheck и диагностика (@/local/router, @/*/router/subscriber/**)
    },
    // storage_manager НЕТ намеренно (issue #3669), см. ниже.
  },
}
```

**Назначение:** Маршрутизация топиков робота. К нему приходят роутеры Vision Pi и Sound Pi и шлюз площадки; сам он
наружу не ходит.

> **Хранилища (`storage_manager`) на роутерах робота нет.** Раньше шаблон держал
> `storages.robot_data` с ключом `robots/**` в памяти. Это подписывало каждый роутер
> (Main, Vision, Sound) на весь трафик робота, и соседние роутеры начинали слать ему
> всё подряд, включая сырые кадры камер (~24 МБ/с на каждый роутер), ради копии,
> у которой не нашлось потребителей (issue #3669). На `transient_local` это не влияет: rmw_zenoh отдаёт
> историю из кэша издателя (`AdvancedPublisher`) по ключу `<топик>/@adv/**`, а `**` не
> матчит verbatim-чанк `@adv`. Хранилище для облака живёт на стороне облака, за
> отдельным шлюзом, — раздел «Облако: откуда оно берёт данные робота».

### Конфигурация сессии (обе Pi)

**Расположение:** `docker/common/config/zenoh_session_config.json5` (адрес роутера `${ZENOH_LISTEN_IP}` подставляет `ros_with_namespace.sh`)

Базовая конфигурация (namespace закомментирован по умолчанию):

```json5
{
  mode: "peer",
  connect: {
    endpoints: ["tcp/localhost:7447"],  // Подключение к локальному роутеру
  },
  listen: {
    endpoints: ["tcp/localhost:0"],  // Случайный порт
  },
  
  // Namespace закомментирован по умолчанию
  // Раскомментируется обёрткой ros_with_namespace.sh
  // namespace: "my/namespace",
}
```

**Сгенерированная конфигурация** во время выполнения в `/tmp/zenoh_session_config.json5`:

```json5
{
  mode: "peer",
  connect: {
    endpoints: ["tcp/localhost:7447"],
  },
  listen: {
    endpoints: ["tcp/localhost:0"],
  },
  
  // Раскомментировано и установлено ros_with_namespace.sh
  namespace: "robots/RBXU100001",
}
```

---

## Как это работает

### Пошаговый процесс

#### 1. Запуск контейнера

Когда запускается сервис Vision Pi:

```bash
docker-compose up oak-d
```

Docker выполняет:

```yaml
command: ["/ros_scripts/ros_with_namespace.sh", "/scripts/start_oak_d.sh"]
environment:
  - ROBOT_ID=RBXU100001
  - ZENOH_CONFIG=/config/zenoh_session_config.json5
```

#### 2. Конфигурация Namespace

`ros_with_namespace.sh` выполняет:

```bash
#!/bin/bash
ROBOT_ID=RBXU100001  # Из окружения

# Генерируем конфигурацию с namespace
GENERATED_CONFIG="/tmp/zenoh_session_config.json5"
cp /config/zenoh_session_config.json5 "$GENERATED_CONFIG"
sed -i "s|// namespace: \"my/namespace\"|namespace: \"robots/$ROBOT_ID\"|g" "$GENERATED_CONFIG"

# Указываем на сгенерированную конфигурацию
export ZENOH_SESSION_CONFIG_URI="$GENERATED_CONFIG"

# Запускаем ноду
exec /scripts/start_oak_d.sh
```

#### 3. Запуск ROS ноды

Нода OAK-D запускается с:

```bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_SESSION_CONFIG_URI=/tmp/zenoh_session_config.json5

ros2 launch depthai_ros_driver camera.launch.py
```

#### 4. Публикация топика

Когда OAK-D публикует `/camera/rgb/image_raw`:

```
ROS нода → rmw_zenoh → Zenoh сессия (с namespace) → Локальный роутер → Главный роутер → Шлюз → Площадка
```

Zenoh видит: `robots/RBXU100001/camera/rgb/image_raw`

#### 5. Подписка вне робота

На площадке (и в облаке, когда оно появится) приходит только то, что пропускает белый список шлюза. Ключ называет
робота и тему:

```bash
# Одна тема одного робота
robots/RBXU100001/0/odom/**

# Та же тема у всех роботов
robots/*/0/odom/**
```

`robots/**` вне робота не пишут: лишнее шлюз не отдаст, а Vision Pi начнёт слать на Main Pi всё подряд (пункт 3 раздела
об облаке).

---

## Тестирование и валидация

### Проверка конфигурации Namespace

**На Vision Pi:**

```bash
# Проверить переменную окружения
docker exec oak-d env | grep ROBOT_ID
# Ожидается: ROBOT_ID=RBXU100001

# Проверить сгенерированную конфигурацию
docker exec oak-d cat /tmp/zenoh_session_config.json5 | grep namespace
# Ожидается: namespace: "robots/RBXU100001",

# Проверить применение конфигурации
docker logs oak-d 2>&1 | grep "Robot ID\|Namespace"
# Ожидается:
# 🤖 Robot ID: RBXU100001
# 📡 Namespace: robots/RBXU100001
```

**На Main Pi:**

```bash
# Проверить REST API Zenoh роутера для топиков
curl http://localhost:8000/@/local/subscriber | jq

# Должны быть видны топики с префиксом robots/RBXU100001/
# Пример:
# {
#   "key": "robots/RBXU100001/camera/rgb/image_raw",
#   ...
# }
```

### Проверка связи с площадкой

Порядок пробы шлюза и сверки таблиц роутеров — `docs/runbooks/quest-site-probe.md`. Облака нет, проверять нечего;
приёмка на день его подключения — в разделе «Облако: откуда оно берёт данные робота».

### Валидация изоляции топиков

**Тест с несколькими роботами:**

```bash
# Робот 1 (RBXU100001)
# Публикует: /cmd_vel → robots/RBXU100001/cmd_vel

# Робот 2 (RBXU100002)  
# Публикует: /cmd_vel → robots/RBXU100002/cmd_vel

# Проверка отсутствия перекрёстных помех - с машины, где работает роутер площадки:
z_sub -e "tcp/127.0.0.1:7447" -k "robots/RBXU100001/0/odom/**"
# Должны быть видны только сообщения от Робота 1
```

---

## Устранение неполадок

### Проблема: Топики робота не видны на площадке

**Проверка:**

1. **Тема есть в белом списке шлюза** — `docker/main/config/site_gateway/whitelist.yaml`. Чего там нет, шлюз не отдаёт.
2. **Шлюз работает и подключён к воротам площадки:**
   ```bash
   # На Main Pi
   docker ps --filter name=zenoh-site-gateway
   docker logs --tail 50 zenoh-site-gateway
   ```
3. **У ноды правильный namespace:**
   ```bash
   docker exec oak-d env | grep ROBOT_ID
   docker exec oak-d cat /tmp/zenoh_session_config.json5 | grep namespace
   ```

Дальше — `docs/runbooks/quest-site-probe.md`.

### Проблема: Неправильный префикс Namespace

**Симптомы:**
- Топики появляются как `robots/default/...` вместо `robots/RBXU100001/...`

**Причина:** ROBOT_ID не передаётся в контейнер

**Решение:**

```bash
# Проверить docker-compose.yaml содержит:
environment:
  - ROBOT_ID=${ROBOT_ID}

# Проверить файл .env:
cat docker/vision/.env | grep ROBOT_ID
# Должно быть: ROBOT_ID=RBXU100001

# Перезапустить с явной переменной окружения:
ROBOT_ID=RBXU100001 docker-compose up -d
```

### Проблема: Namespace не применяется к некоторым нодам

**Симптомы:**
- Некоторые топики имеют namespace, некоторые нет

**Причина:** Сервис не использует обёртку ros_with_namespace.sh

**Решение:**

Проверить `docker-compose.yaml`:

```yaml
# ✅ ПРАВИЛЬНО
services:
  my-node:
    command: ["/ros_scripts/ros_with_namespace.sh", "/scripts/start_node.sh"]
    environment:
      - ROBOT_ID=${ROBOT_ID}

# ❌ НЕПРАВИЛЬНО (отсутствует обёртка)
services:
  my-node:
    command: ["/scripts/start_node.sh"]
```

---

## ROS 2 Domain ID vs Zenoh Namespace

### Ключевые отличия

| Функция | ROS_DOMAIN_ID | Zenoh Namespace |
|---------|---------------|-----------------|
| **Уровень** | Сетевая изоляция | Префикс топика |
| **Назначение** | Предотвращение перекрёстных помех DDS | Иерархическая организация топиков |
| **Видимость** | Ноды в разных доменах не видят друг друга | Все топики видимы, просто с префиксом |
| **Облако** | Не видно в именах топиков | Видно в ключевых выражениях |
| **Случай использования** | Несколько роботов в одной сети | Облачная организация |

### Rob Box использует оба

```
ROS_DOMAIN_ID=0  (по умолчанию)
  └── Все ноды общаются через DDS/Zenoh
      └── Zenoh namespace: robots/RBXU100001/
          └── Все топики с префиксом: robots/RBXU100001/cmd_vel и т.д.
```

**Преимущества:**
- ROS_DOMAIN_ID: Изоляция локальной сети
- Zenoh namespace: Облачная организация и мониторинг

---

## Соображения безопасности

| Участок | Чем защищён |
|---|---|
| Внутри робота | TCP без шифрования по проводу `10.1.1.0/24`; роутеры плат наружу не подключаются (#3672) |
| Робот — площадка | шлюз с белым списком (`default_permission: deny`); ворота площадки пускают только адреса роботов |
| Робот — облако (будущее) | отдельный шлюз со своим белым списком, только внутри оверлея WireGuard |

Zenoh наружу с TLS и сертификатом на каждого робота рассматривали и отклонили: через оверлей проще, и в интернет не
торчит ничего (rbt_infra ADR-0001, §6).

---

## Справочная информация

### Официальная документация

1. **Конфигурация Zenoh:**
   - https://github.com/eclipse-zenoh/zenoh/blob/main/DEFAULT_CONFIG.json5

2. **Дизайн rmw_zenoh:**
   - https://github.com/ros2/rmw_zenoh/blob/rolling/docs/design.md

3. **ROS 2 Namespaces:**
   - https://design.ros2.org/articles/topic_and_service_names.html

4. **Ключевые выражения Zenoh:**
   - https://github.com/eclipse-zenoh/roadmap/blob/main/rfcs/ALL/Key%20Expressions.md

### Файлы проекта

- `docker/common/scripts/ros_with_namespace.sh` - Скрипт-обёртка для namespace
- `docker/common/config/zenoh_session_config.json5` - Шаблон конфигурации сессии (все Pi)
- `docker/common/config/zenoh_router_config.json5` - Шаблон конфигурации роутера (все Pi; адреса узла — `ZENOH_LISTEN_IP`/`ZENOH_CONNECT_ENDPOINTS` в его `docker-compose.yaml`)
- `docker/main/compose.site-gateway.yaml`, `docker/main/config/site_gateway/whitelist.yaml` - Шлюз к площадке и его белый список
- `docker/vision/.env` - Конфигурация ROBOT_ID
- `docs/architecture/NETWORK_TOPOLOGY.md` - Адреса, порты и соединения роутеров Zenoh

---

## История изменений

### 2026-12-23 - Откуда облако берёт данные (#3672)

- Новый раздел «Облако: откуда оно берёт данные робота»: отдельный шлюз со своим белым списком, хранилище на стороне
  облака по поимённым ключам, приёмка. Роутер Main Pi наружу больше не подключается.
- Убраны разделы, описывавшие неработавшую схему: «Облачная топология», тестирование облачного подключения,
  облачные неполадки, черновик TLS.

### 2026-12-17 - Площадка вместо облака (ADR-0178)

- Раздел «Состояние»: облачного роутера нет; вне робота — роутер площадки на katana, робот подключается к нему
  исходящим шлюзом с Main Pi; правила доступа — в шлюзе. Облачные разделы помечены как задуманная схема.

### 2025-10-23 - Первоначальная документация
- Задокументирована функция Zenoh namespace
- Объяснена текущая реализация с ros_with_namespace.sh
- Добавлены диаграммы облачной топологии
- Создано руководство по устранению неполадок
- Добавлены процедуры тестирования

---

**Автор:** AI Agent (GitHub Copilot)  
**Последнее обновление:** 2025-10-24  
**Статус:** Активный - реализация Namespace работает в production
