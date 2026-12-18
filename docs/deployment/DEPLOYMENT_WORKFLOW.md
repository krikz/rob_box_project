# Automated Deployment and Health Check Workflow

## Обзор

Workflow `L: Deploy and Verify` автоматизирует процесс развертывания обновлений на роботе и проверяет работоспособность системы.

**Местоположение:** `.github/workflows/L-Deploy and Verify.yml`

**Важно:** Этот workflow работает **только на self-hosted runner**, так как требует доступа к Raspberry Pi устройствам в локальной сети (10.1.1.x).

## Возможности

- ✅ **Автоматизированный деплой** на Main Pi и Vision Pi через SSH
- ✅ **Выбор ветки** для деплоя (main, develop, feature/test)
- ✅ **Выбор окружения** (production, staging, test)
- ✅ **Self-hosted runner** - всегда выполняется на локальном runner с доступом к Raspberry Pi
- ✅ **Проверка здоровья контейнеров** - статус, логи, ошибки
- ✅ **Проверка ROS2 топиков** - наличие и работоспособность
- ✅ **Автоматическое создание issue** при обнаружении проблем
- ✅ **Умное назначение ответственных**:
  - Критические ошибки → @copilot
  - Предупреждения → @krikz
- ✅ **Dry-run режим** для тестирования без реального деплоя

## Как использовать

### Запуск через GitHub UI

1. Перейти в GitHub → Actions
2. Выбрать workflow **"L: Deploy and Verify"**
3. Нажать **"Run workflow"**
4. Заполнить параметры:
   - **Branch:** Ветка для деплоя (main/develop/feature/test)
   - **Environment:** Окружение (production/staging/test)
   - **Registry source:** Источник Docker образов (skip/github/local)
   - **Dry run:** Сухой прогон (не выполнять реальный деплой)
5. Нажать **"Run workflow"**

### Запуск через GitHub CLI

```bash
# Production деплой из main ветки (GitHub registry)
gh workflow run "L-Deploy and Verify.yml" \
  -f branch=main \
  -f environment=production \
  -f registry_source=github

# Staging деплой из develop ветки (Local build machine registry)
gh workflow run "L-Deploy and Verify.yml" \
  -f branch=develop \
  -f environment=staging \
  -f registry_source=local

# Тестовый деплой с dry-run
gh workflow run "L-Deploy and Verify.yml" \
  -f branch=develop \
  -f environment=test \
  -f registry_source=github \
  -f dry_run=true

# Быстрый деплой без pull образов (использовать существующие локальные)
gh workflow run "L-Deploy and Verify.yml" \
  -f branch=main \
  -f environment=production \
  -f registry_source=skip
```

### Проверки до и после выкатки (`scripts/robot_dev/deploy_gate.py`)

Агент или человек у ПК площадки делает выкатку так: заявка на доске → `pre` → запуск workflow → `post` → строка
«выкатка закончена». Скрипт только читает: `gh`, `git`, ssh к платам, Loki.

```bash
# Можно ли запускать: PR влиты, CI на вершине develop зелёный, нет стенда HIL, контейнеры в норме, робот не говорит.
python scripts/robot_dev/deploy_gate.py pre 5915 5924
# Как легла выкатка: коммит чекаута на трёх Pi, контейнеры, приветствие на Sound Pi, замок стенда на Main Pi.
python scripts/robot_dev/deploy_gate.py post f13f3d132
```

- Итог `pre` — «МОЖНО» (код 0) или «НЕЛЬЗЯ» с причинами (код 1). Итог `post` — «замечаний нет» или замечания.
- Шаг 6 `pre` — справка, не причина отказа: какой код образов влит после сборки. Выкатка берёт вершину develop
  целиком, но код в образах — от коммита сборки (теги `dev-<sha>`). Такой код попадёт на робота только с новой сборкой
  «L: Build All Services» (15.12.2026: #5915 влит через минуту после сборки и в выкатку №9 не попал).
- Адреса и опции — переменными окружения (`DEPLOY_GATE_SSH_MAIN|VISION|SOUND`, `DEPLOY_GATE_SSH_OPTIONS`,
  `DEPLOY_GATE_LOKI`, `DEPLOY_GATE_REPO`), подробности — в начале скрипта. На ПК площадки, где `~/.ssh/config` ведёт к
  платам через katana, прямой путь: `DEPLOY_GATE_SSH_OPTIONS="-o BatchMode=yes -o ProxyJump=none -o ProxyCommand=none"`.

## Параметры workflow

### `branch` (required)

Ветка для деплоя.

**Опции:**
- `main` - Production ветка (стабильная версия)
- `develop` - Development ветка (тестирование)
- `feature/test` - Feature ветка (разработка)

### `environment` (required)

Целевое окружение.

**Опции:**
- `production` - Production окружение (IMAGE_TAG=latest)
- `staging` - Staging окружение (IMAGE_TAG=dev)
- `test` - Test окружение (IMAGE_TAG=test)
- `local` - **DEPRECATED, алиас для `staging` (IMAGE_TAG=dev)**. Тег `local` в
  registry не публикуется (`L-Build Vision/Main Pi Services` используют только
  `dev`/`test`/`latest`), поэтому явный IMAGE_TAG=local приводил к
  `compose pull → "No such image"` и падению деплоя (ретро 18.08,
  issue #1379, kanban t_544e4aa5). Опция сохранена в UI для обратной
  совместимости, но при её выборе workflow логирует WARNING и подставляет
  `IMAGE_TAG=dev` молча. Используй `staging`/`test` явно.

### `registry_source` (required)

Источник Docker образов.

**Опции:**
- `github` (default) - GitHub Container Registry (ghcr.io/krikz/rob_box)
  - Используется для production деплоя
  - Образы собраны через GitHub Actions (L-Build workflows)
- `local` - Local Build Machine Registry (localhost:5000/krikz/rob_box)
  - Используется для быстрого локального тестирования
  - Образы собраны на локальной build machine (L-Build workflows)
  - В 10-20x быстрее pull на Raspberry Pi (локальная сеть)
- `skip` - Не загружать образы, использовать существующие
  - Используется для быстрого перезапуска контейнеров
  - Не обновляет образы, только перезапускает

**Когда использовать:**
- `github` - Для production и staging окружений
- `local` - Для разработки и тестирования с локальной build machine
- `skip` - Для быстрого рестарта без обновления образов

#### Preflight пинов при `local` (issue #5110, #4653)

`environment=production` вместе с `registry_source=local` разрешён (решение
Шифу 22.11.2026, #5110). Слепой бан этой комбинации снят: раньше workflow
делал `exit 1` в Setup, до SSH, и предпроверка пинов для production была
недостижима. На его месте — fail-closed предпроверка пинов. Она обязана
быть reachable и стоять до шагов `Stop Containers`: при отсутствии тегов
деплой падает до любых изменений контейнеров, работающий стек сохранён.

Для production `IMAGE_TAG=latest`, и проверяются не плавающие
`*-humble-latest`, а пины `*-latest-<sha>` из
`docker/{main,vision,sound}/.image-versions.latest` того же checkout'а.
Плавающего тега (`latest`, `dev`, `test`, `local` без суффикса sha) в этих
файлах быть не должно: предпроверка такой пин отвергает.

Перед первым SSH-шагом workflow при `registry_source=local` и `dry_run=false`
запускает `scripts/ci/verify_prod_local_tags.sh <IMAGE_TAG>`. Скрипт читает
пины `docker/{main,vision,sound}/.image-versions.<IMAGE_TAG>` из того же
checkout'а, разрешает каждый `*_TAG` в имя образа
(`TELEOP_TAG=latest-b2e7144` → `teleop-humble-latest-b2e7144`) и проверяет
манифест в `${ROBBOX_REGISTRY_HOST:-192.168.2.122:5000}/krikz/rob_box`.

Fail-closed: отсутствующий в registry пин, плавающий пин (`latest`, `dev`,
`test`, `local` вместо `latest-<sha>`), недоступный registry или отсутствие
файла пинов для запрошенного тега — `::error` с именем отсутствующего тега и
ненулевой код возврата **до** `Stop Containers`. На Pi в этом случае ничего
не тронуто, работающий стек сохранён.

Перепроверка 23.11.2026 (curl `tags/list` с Main Pi, только чтение):
prod-пины `.image-versions.latest` = `latest-b2e7144`, 14 из 16 тегов в
registry есть, `teleop-humble-latest-b2e7144` и
`quest-humble-latest-b2e7144` отсутствуют (плавающие `teleop-humble-latest`
и `quest-humble-latest` на месте, но деплой их не берёт). Такой
production+local preflight останавливает до изменений. Образ
`supercollider` не входит в проверку: у него нет пина `*_TAG`, compose берёт
`${IMAGE_TAG}` напрямую.

#### Preflight «образ собран из исходников чекаута» (issue #5286)

У сервиса часть поведения приходит из образа, часть — из чекаута на плате
(тома compose). Для nav2 параметры и дерево поведения лежат в чекауте
(`docker/main/config`), а узлы дерева и заплатки Nav2 зашиты в образ
(`docker/main/nav2`). Дерево с узлом, которого в образе нет, `bt_navigator`
не загрузит: навигации не будет. Наличие тега в registry этого не ловит.

После шага Setup и до первого SSH workflow запускает
`scripts/ci/check_image_sources.py --image-tag <IMAGE_TAG>` — при любом
`registry_source` и в `dry_run`. Скрипт берёт сервисы с полем `sources` в
`docker/build-manifest.yaml` (сейчас это nav2), читает их пин
`<тег>-<коммит>` из `.image-versions.<IMAGE_TAG>` и сверяет каждый путь из
`sources`: идентификатор объекта git (дерево каталога) в коммите образа и в
HEAD чекаута обязан совпасть. Совпал — содержимое одинаково байт в байт,
какой бы ни была история между коммитами (squash, откат, правки в соседних
каталогах). Чекаут деплоя мелкий (`fetch-depth: 1`), поэтому дерево коммита
образа спрашивается у GitHub двумя запросами GET.

Отказ с `::error` и ненулевым кодом до `Stop Containers`:

- исходники образа менялись после сборки — в сообщении названы коммит образа,
  отличающиеся файлы и что запустить: `L: Build Single Service` с этой ветки
  (`pi_type`, `service` — из сообщения), затем деплой;
- сверить не удалось: пин без коммита (`dev`, `latest`), GitHub не ответил
  за три попытки, коммита образа в репозитории нет. Это тоже отказ, а не
  «свежий».

Замер 10.12.2026 на develop `cab321b7a`: `dev` — nav2 `dev-0f023c4`, исходники
совпадают, деплой идёт; `latest` и `test` — пины `latest-b2e7144` (20.10.2026)
и `test-ab716f0` (23.10.2026), с тех пор в `docker/main/nav2` изменён
`Dockerfile` и добавлено 11 файлов, деплой с `environment=production` или
`test` останавливается на этой проверке до пересборки nav2 под этот тег.

Чтобы сверять ещё один сервис, достаточно поля `sources` в манифесте: список
путей от корня репозитория, из которых собирается образ. Широкий путь
(`docker/main`, `.`) даст отказ на любой правке рядом, поэтому называть нужно
ровно то, что копирует Dockerfile.

**Важно:** Этот workflow всегда выполняется на self-hosted runner, так как Raspberry Pi устройства находятся в локальной сети и недоступны из GitHub hosted runners.

### `dry_run` (optional)

Сухой прогон без реального деплоя.

**Использование:**
- `false` (default) - Выполнить реальный деплой
- `true` - Только показать что будет сделано

**Когда использовать:**
- Тестирование workflow
- Проверка параметров перед реальным деплоем

### `quiet_start_minutes` (optional, #5725)

Тихий старт: после деплоя робот не здоровается вслух.

**Зачем.** Деплой пересоздаёт `voice-assistant`, и через 12 с после старта робот говорит приветствие; полный
деплой добавляет объявление джойстика. 14.12.2026 владелец попросил тишины на время созвона, и из-за одного
приветствия остановились все деплои и стенд HIL.

**Когда ставить.** Только по слову владельца о тишине. Приветствие при старте - требование владельца
(14.12.2026): по фразе видно и слышно, что робот загрузился. Проверка ключа, поздний час и удобство стенда - не
основания. В `triggered_by_reason` назовите слово владельца: что он сказал и когда. Причина, которая владельца не
называет («владелец», «Шифу»), останавливает деплой на шаге проверки ключа, до первого шага на роботе.

**Использование:**
- `0` (default) - отметку не ставить. Робот здоровается, как раньше.
- `1`…`240` - на столько минут от момента записи поставить отметку тихого старта.

```bash
gh workflow run "L: Deploy and Verify" --ref develop \
  -f environment=staging -f registry_source=local \
  -f quiet_start_minutes=30 \
  -f triggered_by_agent=<кто запускает> \
  -f triggered_by_reason="владелец <дата и время>: <что сказал о тишине>"
```

**Что делает деплой.**

1. До первого шага на роботе проверяет значение ключа и причину запуска. Неверное значение или причина без слова
   владельца останавливают деплой, пока стек цел.
2. На Sound Pi, до остановки контейнеров, пишет файл `docker/sound/data/voice/quiet_start.json` (в контейнере -
   `/data/quiet_start.json`). Пишет `scripts/deploy/quiet_start_marker.sh`: через работающий `voice-assistant`,
   затем напрямую, затем через sudo - каталог на плате принадлежит root.
3. После старта стека показывает, что лежит на плате, и подтвердили ли тихий старт узлы голоса: узел, принявший
   отметку, пишет в журнал `quiet_start=on до <время>…`, не принявший - `quiet_start=off (<причина>)`.
4. В сводке деплоя печатает строку `Quiet start: …`.

**Что в отметке.** Узлам голоса нужны два поля: `until_epoch` (секунды UTC - срок) и `boot_id` (загрузка платы, в
которой отметка записана). Отметка действует, пока срок не вышел и плата не перезагружалась. После выключения и
включения робота отметка не действует при любых часах: робот здоровается (#1003). Остальные поля - кто поставил,
причина, номер запуска - для журнала.

**Чего ключ не обещает.**

- Отметку читают узлы голоса. Пока в образе `voice-assistant` чтения отметки нет, ключ ничего не меняет: деплой
  предупредит строкой «узлы голоса тихий старт не подтвердили», а робот поздоровается.
- Объявление «Джойстик подключен» отметка не глушит: его говорит узел `teleop` на Main Pi от имени `system`, как и
  тревогу сторожа близости (#5725).
- Ответы на обращение человека отметка не глушит: она про стартовые звуки.
- Отказ записи деплой не останавливает. В сводке будет «Тихий старт НЕ поставлен» и причина.

**Снять отметку раньше срока** (на Sound Pi): `docker exec voice-assistant rm -f /data/quiet_start.json`.
**Посмотреть отметку** (на Sound Pi): `bash ~/rob_box_project/scripts/deploy/quiet_start_marker.sh show`.

### `restart_scope` (optional, #6109)

Какие контейнеры выкатка пересоздаёт.

- `changed` (default с 17.12.2026, #6153) - только изменившиеся. Стек платы не снимается.
- `all` - весь стек платы, как раньше: `compose down`, потом `up --force-recreate`.

**Зачем.** Каждая сборка даёт всем образам новый тег `dev-<коммит>`. Раньше выкатка снимала и поднимала все 36
контейнеров трёх плат, даже когда менялись 2 образа. Вместе с ними перезапускались `rtabmap` (после перезапуска
локализация прыгает, #5882), лидар, моторы и роутеры zenoh.

**Как выкатка решает, что пересоздать** (`scripts/deploy/plan_recreate.py`, на плате, из каталога `docker/<роль>`).
Сверка идёт с работающими контейнерами, а не с прежним чекаутом.

1. Образ. Если под новым тегом тот же образ (тот же ID), переменной-пину возвращается прежний тег, и compose
   контейнер не трогает. Если образа под новым тегом на плате нет, план сначала его скачивает (`--pull-missing`).
2. Файлы из git под bind-томами сервиса внутри репозитория. Файл новее контейнера - контейнер пересоздаётся. Тома
   вне репозитория (`/:/rootfs:ro` у cadvisor) не считаются.
3. Возраст. Контейнер старше 24 ч пересоздаётся.
4. Роутер zenoh платы. Если он пересоздаётся, пересоздаются все службы платы.

Остальное решает `docker compose up -d`: сменились образ или настройки сервиса - он пересоздаёт контейнер.

**Файлы, которые стек не читает** - в `docker/<роль>/.recreate-ignore` (путь от каталога проекта, шаблон
`fnmatch`). Их правка не повод пересоздавать. Пример: `docker/main/.recreate-ignore` - `config/site_gateway/*`.
У служб Main том `./config:/config` целиком, а эти файлы читает только шлюз площадки.

**Как читать отчёт.** Шаг `[<плата>] Start Containers` пишет план (строки с `#`) и итог:

```
up_changed [Main Pi]: пересозданы: perception; не тронуто: 14
```

Если план не составлен, выкатка снимает стек и поднимает его целиком (предупреждение
`restart_scope=changed`). Сервисы других профилей (`sensor-bridge`, профиль `sensors`) поднимаются в записанном
окружении выкатки (`deployed_env.sh exec`).

**Проверка журналов для контейнеров, которые выкатка не пересоздала** (`scripts/ci/check_container_logs.py`).
Окно журнала - с начала выкатки (`DEPLOY_STARTED_AT`). В отчёте два блока без счётчиков:

- `DEPLOY TRANSIENT` - «Нода упала» в окне выкатки: ноду пересоздала эта выкатка в соседнем контейнере.
- `BEFORE DEPLOY` - сводка health_monitor о событии старше окна выкатки (возраст `(Ns ago)`).

**Полный перезапуск.** Передайте ключ явно:

```bash
gh workflow run "L: Deploy and Verify" --ref develop \
  -f environment=staging -f registry_source=local \
  -f restart_scope=all \
  -f triggered_by_agent=<кто запускает> -f triggered_by_reason="<почему нужен полный перезапуск>"
```

**Чего выкатка не делает.** Шлюз площадки на Main (`docker/main/compose.site-gateway.yaml`, проект
`site-gateway`) выкатка не поднимает и не перезапускает. После правки `config/site_gateway/` перезапустите его
на Main Pi с тем же окружением:

```bash
cd ~/rob_box_project/docker/main
ENVS=$(docker inspect zenoh-site-gateway --format '{{range .Config.Env}}{{println .}}{{end}}')
ZENOH_SITE_ENDPOINT=$(printf '%s\n' "$ENVS" | sed -n 's/^ZENOH_SITE_ENDPOINT=//p') \
ZENOH_LISTEN_IP=$(printf '%s\n' "$ENVS" | sed -n 's/^ZENOH_LISTEN_IP=//p') \
  docker compose -p site-gateway -f compose.site-gateway.yaml up -d --force-recreate
```

Проверка: `docker inspect zenoh-site-gateway --format '{{.State.Health.Status}}'` - `healthy`; новые темы есть в
`/tmp/zenoh_site_gateway.json5` внутри контейнера.

## Процесс деплоя

### 1. Setup (подготовка)

- Установка SSH и sshpass
- Настройка переменных окружения
- Определение IP адресов Pi
- Настройка источника Docker образов (registry prefix)

### 2. Verification (проверка готовности) 🆕

**Добавлено в версии от 2025-10-29**

Проверяет наличие необходимых инструментов и доступность целевых хостов:

#### SSH Tools Check
```
✅ ssh: /usr/bin/ssh
   OpenSSH_9.x, OpenSSL x.x.x
✅ sshpass: /usr/bin/sshpass
```

Если инструменты отсутствуют:
```
❌ ERROR: 'sshpass' command not found in runner
❌ DEPLOYMENT FAILED: Missing required SSH tools
```

#### Network Connectivity Check

Проверяет доступность Raspberry Pi:

**Vision Pi (10.1.1.21):**
- ICMP ping test (1 пакет, таймаут 2 сек)
- SSH port (22) TCP connection test (таймаут 3 сек)

**Main Pi (10.1.1.20):**
- ICMP ping test (1 пакет, таймаут 2 сек)
- SSH port (22) TCP connection test (таймаут 3 сек)

Если хосты недоступны:
```
❌ Vision Pi SSH port (22) is NOT accessible
❌ DEPLOYMENT FAILED: Target hosts unreachable

Possible reasons:
  • GitHub Actions runners cannot reach private network IPs (10.1.1.x)
  • This workflow requires a self-hosted runner on the same network
  • Devices may be powered off or network is down
  • Firewall blocking connections

Solutions:
  1. Use a self-hosted GitHub Actions runner on the local network
  2. Set up a VPN connection from GitHub runners to your network
  3. Use SSH tunneling or a bastion host with public IP
```

**Важно:** Эта проверка пропускается в dry-run режиме.

### 3. Подготовка трёх плат — до первой остановки (#3660)

Платы по очереди Vision → Sound → Main. На этой фазе контейнеры работают, ничего не останавливается.

```
📥 Update Code
   └─> git reset --hard <коммит запуска>   (scripts/deploy/pin_checkout.sh, #5459)

🗂 Host files, ресурсный пак, .image-versions
   └─> scripts/deploy/sync_host_files.sh, модели и сэмплы, теги образов из чекаута

📦 Pull Docker Images
   └─> docker compose pull
```

Отказ любого шага подготовки на любой плате останавливает деплой, пока ни один контейнер не тронут. До 15.12.2026
каждая плата шла целиком («Update → Pull → Stop → Start»), и 08.12.2026 таймаут Pull на Main Pi оставил робота
обновлённым наполовину: Vision Pi и Sound Pi уже работали на новых образах.

### 3a. Остановка и запуск: Vision → Sound → Main (ADR-0159 §3.4)

```
🕒 Sync System Time
🛑 Stop Containers
   ├─> restart_scope=changed (default): стек не снимается
   └─> restart_scope=all: docker compose down --remove-orphans
🚀 Start Containers
   ├─> restart_scope=changed: scripts/deploy/up_changed.sh - только изменившиеся контейнеры
   └─> restart_scope=all: docker compose up -d --force-recreate
```

Подробно - раздел «`restart_scope`» в параметрах workflow.

Каждая плата запускается до остановки следующей. Перед остановкой Sound Pi ставится отметка тихого старта
(`quiet_start_minutes`, #5725), перед остановкой Main Pi удаляется `mapping_state.json` (#5045).

#### Деплой закреплён на коммит запуска (#5459)

Раннер и три платы берут один коммит: тот, на котором создан запуск (`github.sha`). Голову ветки на момент своего
шага не берёт никто.

1. Шаг `[All Pi] Fetch the run commit` идёт до первого изменения на роботе. Он проверяет, что коммит запуска есть
   в репозитории каждой платы; три платы опрашиваются параллельно (#3660). Плата без коммита останавливает деплой: ни
   один контейнер ещё не тронут.
2. Шаг `[<плата>] Update Code` ставит чекаут платы на коммит запуска и сверяет `HEAD`. Не сошлось — шаг падает до
   остановки контейнеров этой платы.
3. Сводка деплоя называет коммит: строка `Commit:`.

Оба шага исполняет `scripts/deploy/pin_checkout.sh`.

Следствия:

- PR, влитый после запуска деплоя, этим деплоем на робота не попадает. Чтобы выкатить его, запустите новый деплой.
- Пин образа, который сборка закоммитила после запуска деплоя, этим деплоем не используется. Перед запуском
  проверьте, что коммит пина уже в ветке: `git log origin/develop -3`.
- Повтор запуска кнопкой Re-run выкатывает тот же коммит.

Что было раньше: шаг платы делал `git reset --hard origin/<ветка>`, и каждая плата брала голову ветки в момент
своего шага. Деплой 48776641119 (11.12.2026): Vision Pi получила `f21ec34be`, Sound Pi и Main Pi — `091f3b0b4`,
а запуск был создан на `d42dc4f6d`. Три неудачные попытки шага заканчивались кодом 0, и деплой шёл на прежнем чекауте.

#### Порядок старта: ноды ждут готовности zenoh-router (#5039)

`docker compose up -d` поднимает контейнеры за доли секунды, и ноды успевают
открыть сессию у zenoh раньше, чем роутер готов их принимать. На Main Pi это
проявляется не как ошибка compose, а как падение или зависание nav2:

```
zenoh ... panicked: Invalid Key Expr '$.164c6834d94a': '$' is only allowed in '$*'
...
[ros2run]: Aborted
```

Поэтому у всех сервисов, которым нужен роутер, зависимость задана длинной
формой:

```yaml
depends_on:
  zenoh-router:
    condition: service_healthy
```

У `zenoh-router` есть healthcheck на admin API `:8000` (`start_period: 30s`),
и от него зависят 11 сервисов. Прочие зависимости (например, `twist-mux` у
`teleop`) остаются `condition: service_started` — это ровно прежнее поведение
короткого списка, порядок между ними не меняется.

**Что измерено.** Контролируемые опыты 23.11.2026 на Main Pi (сырьё и разбор —
issue #5039):

- одновременный холодный старт роутера и нод ломал nav2 в 3 опытах из 4;
  четвёртый одновременный старт — при восстановлении стенда — прошёл. Это
  вероятностная гонка, а не детерминированный отказ;
- старт «роутер до healthy, затем остальные» дал healthy nav2 2/2 за 60 с;
- сам `depends_on: zenoh-router: condition: service_healthy` — **4 успешных
  старта из 5** (22:18–23:10Z). В четырёх из них compose ждёт
  `Container zenoh-router Healthy`, nav2 стартует через +7,4…+8,4 с после
  роутера, `nav2 healthy` со 60-й секунды до t=240s, 12 замеров подряд без
  провалов, `/controller_server` active, паник zenoh 0, 12 контейнеров Up.
  Healthy-статус замерялся только у nav2 и роутера: у imu-filter, lslidar,
  rtabmap и robot-state-publisher healthcheck нет вовсе;
- **пятый старт (trial 3, 22:55Z) упал при соблюдённом порядке**: роутер
  StartedAt `22:55:36.131Z`, nav2 `22:55:43.512Z`, а через 16 с паника, уже с
  другим keyexpr:

  ```
  panicked at .../zenoh/src/net/routing/dispatcher/resource.rs:764:22:
  called `Result::unwrap()` on an `Err` value: Invalid Key Expr ``:
  empty chunks are forbidden, as well as leading and trailing slashes
  [ros2run]: Aborted
  ```

  то есть порядок контейнеров — не единственная причина: падает и после
  healthy-роутера. В сыром логе первой паники (одновременный старт) между
  кавычками не имя топика, а 33 байта мусора, хвост которых посимвольно равен
  хвосту ZID той же сессии, — в `keyexpr::new(…).unwrap()` попадает битый
  буфер, прочитанный с неверной длиной/смещением;
- один `docker restart nav2` при уже поднятом роутере поднимал nav2 2/2 за
  30–45 с;
- **пустой keyexpr — это буквально ноль байт**, и он ловился раньше:
  21.11.2026 в 18:53:04.191Z при простом `docker restart nav2` на уже
  поднятом стеке (образ `nav2-humble-dev-1025779`). `sed -n '114p'
  boot_window.log | xxd` в `/tmp/nav2_boots_1121_round2/boot_5/` даёт
  `Invalid Key Expr` с двумя подряд идущими обратными кавычками и нулём
  байт между ними. Действие записано как `ACTION=docker restart nav2`; роутер в
  том опыте не перезапускался, но его состояние ровно в момент паники тогда
  не снималось — это недосмотр, а не замер. Значит, порядок контейнеров этот
  вариант паники не объясняет вообще.

**Что из этого следует.** `condition: service_healthy` гонку **не устраняет**.
«Снижает частоту» — правдоподобно, но не доказано: 4 успеха из 5 против 1 из 4
при одновременном старте даёт точный тест Фишера p ≈ 0,17, на таком числе
опытов эффект не отличить от случайности. Поэтому эта зависимость — уменьшение
окна гонки, а не страховка. Страховка первого порядка — однократный
перезапуск nav2 в гейте `scripts/ci/wait_nav2_active.sh` (роутер уже healthy,
рестарт поднимает nav2 — см. пункт выше). С 23.11.2026 (решение Шифу, #5149)
этот рестарт **выключен по умолчанию**: гейт честно краснеет с причиной, а не
лечит контейнер сам — самолечение давало ложный зелёный и прятало диагноз.
Включить можно только руками, входом `nav2_restart_on_fail` у `L: Deploy and
Verify` (`NAV2_RESTART_ON_FAIL=1`): тогда ровно один рестарт, и только если
провал подтверждён второй пробой; таймаут пробы рестарт не лечит, после
рестарта принимается только свежая запись Health.Log. Поведение гейта при
включённом рубильнике детерминировано — повтор ровно один, исход видимый, —
но успех не гарантирован: 23.11 такой рестарт поднял nav2 2/2 за 30–45 с, а на образе
21.11 пять простых рестартов дали 2 PASS из 5 (2 × `Illegal instruction`, 1 ×
эта паника пустого keyexpr; `/tmp/nav2_boots_1121_round2/REPORT.md`).

**Что не проверено.** Все эти замеры — руками на стенде. Что тот же порядок
даёт первый `L: Deploy and Verify` с этим compose — ещё нет: боевой деплой
предстоит. Причина второго вида паники (пустой/битый keyexpr уже после
healthy-роутера) не найдена: порядок старта её не объясняет вообще — та же
паника ловилась при простом рестарте контейнера с уже поднятым стеком (21.11,
`boot_5`); матрица опытов намечена, опыты не запускались.

Гард структуры: `tests/unit/docker/test_main_compose_zenoh_start_order.py` —
короткая форма `- zenoh-router` у любого сервиса валит тест.

#### После перезагрузки юнит поднимает то, что поставил деплой (#5324)

Шаг «Start Containers» экспортирует `IMAGE_TAG`, `SERVICE_IMAGE_PREFIX` и `*_TAG` из
`.image-versions.<IMAGE_TAG>` и перед `compose up` записывает их на плату — **запись деплоя**
`docker/<роль>/.deployed.env` (вне git, `scripts/deploy/deployed_env.sh record`). Сбой записи —
предупреждение в логе шага, `compose up` он не отменяет.

Юнит `robbox-<роль>.service` запускает прежнюю команду `docker compose up -d --pull never`
через `scripts/deploy/deployed_env.sh exec`. Скрипт выбирает окружение из кандидатов:

| Кандидат | Откуда | Когда идёт первым |
|---|---|---|
| запись | `.deployed.env` | запись сделана на коммите, который сейчас в чекауте |
| версии | `.image-versions.<IMAGE_TAG из .env>` | записи нет или она с другого коммита |
| `.env` | только `.env` | других кандидатов нет |

Берётся первый кандидат, все образы которого лежат на плате. Если такого нет — первый по
порядку: `compose up` упадёт и назовёт недостающий образ. Выбор и причина — в журнале юнита
(`journalctl -u robbox-<роль>.service`, строки `deployed_env:`). Посмотреть выбор, ничего не
запуская:

```bash
cd ~/rob_box_project/docker/<роль> && bash ../../scripts/deploy/deployed_env.sh show
```

Поднять стек руками с тем же окружением:

```bash
cd ~/rob_box_project/docker/<роль> && bash ../../scripts/deploy/deployed_env.sh exec docker compose up -d --pull never
```

Зачем. С одним `.env` юнит собирал имена образов с голым тегом канала (`…-humble-dev`), а деплой
ставит SHA-теги (`…-humble-dev-31dca63`). Образов с голым тегом на плате нет, а юнит при остановке
делает `compose down` — после штатной перезагрузки стек не поднялся бы (Sound Pi, 09.12.2026, #5324).

Пока новый юнит не установлен, на плате работает старый: перезагружать её штатно нельзя.
Проверка: `systemctl cat robbox-<роль>.service | grep deployed_env.sh`.

#### Хостовые файлы платы следуют чекауту (#4375)

Юнит автозапуска `robbox-<роль>.service`, агент доставки chuangong, настройка needrestart и другие файлы из таблицы ниже лежат на плате вне
чекаута: `/etc/systemd/system`, `/opt/rob_box/chuangong`, `/etc/needrestart/conf.d`, `/usr/local/sbin`, `/etc/ssh/sshd_config.d`. Обновление чекаута их не меняет. Замер 09.12.2026: агент на
трёх платах был 0.1.0 при 0.2.3 в репозитории, а юнит из #5324 на Sound Pi и Main Pi ставили руками.

Шаг деплоя «Host files follow the checkout» на каждой плате после обновления чекаута выполняет:

```bash
cd ~/rob_box_project && bash scripts/deploy/sync_host_files.sh --role <роль> --apply
```

| Что | Откуда | Когда меняется | Чего скрипт не делает |
|---|---|---|---|
| `robbox-<роль>.service` (Sound Pi, Main Pi) | `host/<роль>/` | файл на плате отличается от файла в чекауте | не запускает и не перезапускает юнит; делает только `daemon-reload` |
| агент chuangong (три платы) | `host/chuangong/` | отличается код или юниты `chuangong.service`, `chuangong.timer` | не меняет `/etc/chuangong/chuangong.env`; таймер не включает и не выключает (изменённый `chuangong.timer` перезапускает, только если таймер активен) |
| `/etc/needrestart/conf.d/50-robbox.conf` (три платы) | `host/common/needrestart/` | файла на плате нет или он отличается от файла в чекауте | не трогает ни одну службу |
| срок старта containerd `containerd.service.d/10-robbox-start-timeout.conf` (три платы) | `host/common/containerd/` | файла на плате нет или он отличается | не перезапускает containerd: срок действует с его следующего старта; делает только `daemon-reload` |
| часы `robbox-clock-save`: скрипт, служба, таймер (три платы) | `host/common/clock/` | файлов на плате нет или они отличаются | таймер включает только при первой установке; позже не включает и не выключает |
| журналы `robbox-docker-log-repair`: скрипт, юнит (три платы) | `host/common/docker-logs/` | файлов на плате нет или они отличаются | юнит включает только при первой установке и не запускает; docker не перезапускает |
| `/etc/ssh/sshd_config.d/10-ipqos-none.conf` (три платы) | `host/common/ssh/` | файла на плате нет или он отличается | не перезапускает sshd: делает `reload`, открытые сеансы остаются; не оставляет файл, который sshd не принял или который не действует |
| настройки chrony `/etc/chrony/chrony.conf` (три платы) | `scripts/maintenance/setup_chrony.sh --print-config` | файл на плате писал `setup_chrony.sh` для этой же роли, и он отличается от того, что скрипт пишет сейчас | не трогает файл без маркера `setup_chrony.sh`; не меняет адрес сервера времени и сеть `allow`; не запускает остановленный chrony; не оставляет файл, с которым chrony не стартовал |
| правило udev платы датчиков `/etc/udev/rules.d/99-robbox-sensor-hub.rules` (Sound Pi) | `host/sound/udev/` | файл на плате уже стоит и отличается от файла в чекауте | не ставит правило на плату, где его нет; не трогает контейнеры; после установки перечитывает правила udev и заново проходит по последовательным устройствам |
| ARP одним адаптером `/etc/sysctl.d/60-robbox-arp.conf` (три платы) | `host/common/sysctl/` | файла на плате нет или он отличается (признак — каталог `/etc/sysctl.d`) | не трогает роутер робота и службы; не оставляет файл и значения, которые ядро не приняло |

Правила:

- Шаг идёт только при деплое `develop` и `main`. Ветка e2e-раунда хостовые файлы не меняет.
- Юнит и агента скрипт приводит к чекауту, только если они на плате уже установлены. Первая установка — `scripts/setup/setup_node.sh`.
- Файл needrestart скрипт ставит и тогда, когда его на плате ещё нет: это настройка уже установленной программы (есть каталог `/etc/needrestart/conf.d`). Файл переводит needrestart в режим списка. Без него Ubuntu после автоматического обновления библиотек сама перезапускает сеть, время, containerd и службу Hailo на работающем роботе (#5364, замер 10.12.2026). С файлом новая библиотека начинает действовать после перезагрузки платы; список служб, которые ждут перезапуска, показывает `sudo needrestart -r l`.
- Срок старта containerd, часы и починку журналов скрипт тоже ставит на плату, где их ещё нет. Признаки: юнит `containerd.service`, каталог `/etc/chrony`, юнит `docker.service` (#5324, #5349, #5384).
- Файл sshd (#5535) содержит одну настройку: `IPQoS none`. С ним sshd не метит свои пакеты классом обслуживания. Без него ответы sshd идут с меткой 0x10 или 0x08. 12.12.2026 точка доступа Wi-Fi площадки перестала доставлять сборочной машине кадры одного приоритета, обе метки попадали в него, и ssh на три платы висел. Скрипт ставит файл, если sshd читает каталог `/etc/ssh/sshd_config.d` (каталог есть, в `sshd_config` есть строка `Include`). Порядок: установка, `sshd -t`, сверка действующего значения (`sshd -T`), `systemctl reload ssh`, если служба работает. При любом отказе скрипт возвращает прежний файл: настройки, которые sshd не принял, на плате не остаются.
- Для `IPQoS` sshd берёт последнее значение из своих файлов (замер на OpenSSH 8.9, 9.2, 9.6 и 10.2). Строка `IPQoS` в файле `sshd_config.d` с более поздним именем или в `sshd_config` после `Include` перебивает наш файл. Тогда скрипт файл не оставляет, и предупреждение повторяется при каждом деплое. Проверка на плате: `sudo sshd -T | grep -i '^ipqos'` — должно быть `ipqos none none`.
- ssh самого деплоя тоже не метит пакеты: в `SSH_OPTS` стоит `-o IPQoS=none`.
- Настройки chrony (#5349). Клиент (Vision Pi, Sound Pi) шагает за Main Pi всегда: `makestep 1.0 -1`. С тремя шагами клиент после включения питания тратил их на сохранённые часы Main Pi и догонял его плавно: 12.12.2026 Sound Pi отставал на 23 минуты. chronyd читает настройки только при старте, поэтому после установки файла скрипт перезапускает работающий chrony. Перезапуск начинает счёт шагов заново: часы, которые chrony подтягивал плавно, сразу шагают. Настройки Main Pi не изменились — сервер времени не перезапускается.
- Если chrony с новым файлом не стартовал, скрипт возвращает прежний файл и запускает chrony с ним. Первая установка chrony и выбор роли — `scripts/maintenance/setup_chrony.sh --role <роль>` (его зовёт `scripts/setup/setup_node.sh`).
- Правило udev платы датчиков (#5611) даёт ей постоянное имя `/dev/sensor_hub`: в нём USB-номера модуля YD-RP2040 (`2e8a:800a`) и ходовых TTL-USB конвертеров. Первый раз правило ставит `scripts/setup/setup_node.sh sound`; скрипт только держит его равным чекауту. Уже подключённая плата получает имя без перетыкания. Мост `sensor-bridge` (профиль `sensors`) шаг «[Sound Pi] Start Containers» поднимает всегда, воткнута плата датчиков или нет: контейнер видит живой `/dev` Sound Pi, мост ждёт имя `/dev/sensor_hub` и начинает обмен, когда оно появилось, а перетыкание платы переживает без деплоя. Сбой моста — предупреждение, деплой остального стека не падает.
- ARP одним адаптером (#5952). У платы провод (`eth0`, 10.1.1.1x) и Wi-Fi (`wlan0`, 10.1.1.2x) в одной подсети. С настройками ядра по умолчанию на ARP-запрос роутера отвечают оба адаптера, роутер запоминает ответ Wi-Fi и шлёт плате по Wi-Fi: 16.12.2026 2 МБ на 10.1.1.10/.11/.12 пришли на `wlan0` всех трёх плат, ssh временами висел 40–60 с. Файл ставит `arp_ignore=1` и `arp_announce=2`. Порядок: установка, `sysctl -p` с этим файлом, сверка действующих значений (`sysctl -n`); если ядро их не приняло, возвращаются прежний файл и прежние значения. Затем плата удаляет запись шлюза (`ip neigh del`) и один раз пингует его с основного интерфейса: роутер по ARP-запросу платы переучивает её адрес на провод сразу. Проверка на плате: `sysctl net.ipv4.conf.all.arp_ignore net.ipv4.conf.all.arp_announce` — `1` и `2`; входящий трафик на 10.1.1.1x растит счётчик `eth0`, а не `wlan0` (`/proc/net/dev`). Wi-Fi-адрес платы (10.1.1.2x) работает как раньше — через её Wi-Fi.
- На Vision Pi юнит по-прежнему переставляет шаг «Reinstall Systemd Units»: в `host/vision` своего юнита нет.
- Сбой шага — предупреждение `Host files sync (#4375)` в итоге деплоя. Деплой продолжается, плата работает на прежних файлах.
- ADR-0159 §2.5 откладывал такой шаг для Sound Pi, «пока `robbox-sound.service` не понадобится в CI». #5324 — этот случай.

Посмотреть расхождения на плате, ничего не меняя:

```bash
cd ~/rob_box_project && bash scripts/deploy/sync_host_files.sh --role <роль>
```

Привести к чекауту руками, если шаг деплоя дал предупреждение (нужен sudo):

```bash
cd ~/rob_box_project && bash scripts/deploy/sync_host_files.sh --role <роль> --apply
```

### 4. Initialization Wait

```
⏳ Wait 30 seconds for container initialization
```

### 5. Health Checks

#### Container Status Check

Проверяет статус всех контейнеров через `docker compose ps`:
- ✅ Running - контейнер работает
- ❌ Exited/Error - контейнер упал

#### Container Logs Check

Анализирует последние 100 строк логов каждого контейнера:

**Критические ошибки:**
- `CRITICAL`
- `FATAL`
- `ERROR.*failed`
- `segmentation fault`
- `core dumped`

**Предупреждения:**
- `WARN`
- `WARNING`

#### ROS2 Topics Check

Проверяет наличие ROS2 топиков в контейнерах:

**Vision Pi:**
- `/oak/rgb/image_raw/compressed` - RGB камера
- Другие топики от OAK-D

**Main Pi:**
- Проверяет общее количество топиков
- Должно быть > 5 топиков для нормальной работы

### 6. Issue Creation (при ошибках)

Если обнаружены проблемы, workflow формирует отдельные records проблем и проверяет, есть ли уже открытый deployment issue для каждой из них.

#### Как работает дедупликация

Для каждой проблемы строится стабильная сигнатура:

`deploy-problem:<environment>:<scope>:<container>:<kind>:<hash>`

Сигнатура добавляется в issue body как скрытый marker:

`<!-- deploy-signature: ... -->`

Перед созданием нового issue workflow:

1. Нормализует текст проблемы, убирая run-specific шум
  - timestamps
  - workflow run URLs
  - IP/числовые значения, если они не меняют тип проблемы
2. Ищет открытые issues с label `deployment`
3. Если marker уже существует — issue **не создается повторно**
4. Если marker новый — создается **только один** новый issue для этой конкретной проблемы

Это предотвращает спам одинаковыми auto-generated багами после каждого деплоя.

#### Критические проблемы → `bug`, `critical`, `deployment`

**Условия:**
- CRITICAL/FATAL ошибки в логах
- Контейнеры не запущены
- Отсутствуют обязательные ROS2 топики

**Labels:** `bug`, `critical`, `deployment`

**Issue содержит:**
- scope (`vision` / `main`)
- container
- kind (`container_status`, `critical_log`, `warning_log`, `topic_check`)
- нормализованное summary
- signature marker для дедупликации
- ссылку на workflow run
- краткий evidence excerpt
- quick commands для диагностики

#### Warning-проблемы → `bug`, `deployment`

**Условия:**
- Только WARNING в логах
- Все контейнеры запущены
- Частичные проблемы с топиками

**Labels:** `bug`, `deployment`

**Issue содержит:**
- описание конкретной проблемы
- signature marker для дедупликации
- evidence excerpt
- рекомендации по проверке

#### Что происходит при повторном деплое

- та же проблема снова найдена → workflow пишет в лог, что duplicate skipped
- новая проблема того же контейнера, но с другой сигнатурой → создается новый issue
- несколько разных проблем в одном деплое → может быть создано несколько разных issues

### 7. Summary

Финальная сводка деплоя:

```
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
📊 DEPLOYMENT SUMMARY
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

Branch: main
Environment: production
Image Tag: latest
Timestamp: 2025-10-28 21:00:00 UTC

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Vision Pi (10.1.1.21)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Containers Healthy: true
Failed Containers: 0
Critical Errors: 0
Warnings: 2
Topics Status: true

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Main Pi (10.1.1.20)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Containers Healthy: true
Failed Containers: 0
Critical Errors: 0
Warnings: 1
Topics Status: true

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
✅ DEPLOYMENT SUCCESSFUL
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
```

## Типичные сценарии использования

### Сценарий 1: Production деплой

После успешного тестирования в develop, разворачиваем в production:

```bash
# 1. Убедиться что main ветка содержит нужные изменения
git checkout main
git pull

# 2. Запустить деплой из GitHub registry
gh workflow run "L-Deploy and Verify.yml" \
  -f branch=main \
  -f environment=production \
  -f registry_source=github

# 3. Следить за прогрессом
gh run watch

# 4. Проверить результаты
# - Если успешно - всё готово
# - Если ошибки - автоматически создан issue
```

### Сценарий 2: Staging тестирование

Тестируем develop ветку перед мерджем в main:

```bash
# 1. Запустить деплой в staging из GitHub registry
gh workflow run "L-Deploy and Verify.yml" \
  -f branch=develop \
  -f environment=staging \
  -f registry_source=github

# 2. Проверить работоспособность
# - Логи в workflow
# - SSH на Pi для ручной проверки

# 3. Если всё ОК - мерджить в main
git checkout main
git merge develop
git push
```

### Сценарий 3: Быстрый рестарт

Перезапустить контейнеры без обновления образов:

```bash
gh workflow run "L-Deploy and Verify.yml" \
  -f branch=main \
  -f environment=production \
  -f registry_source=skip
```

### Сценарий 4: Тестирование workflow

Проверить работу workflow без реального деплоя:

```bash
gh workflow run "L-Deploy and Verify.yml" \
  -f branch=develop \
  -f environment=test \
  -f registry_source=github \
  -f dry_run=true
```

### Сценарий 5: Feature тестирование (Local build machine)

Развернуть feature ветку для быстрого тестирования с локальной build machine:

```bash
# 1. Создать feature ветку и запушить
git checkout -b feature/my-feature
# ... внести изменения ...
git push

# 2. Собрать образы на локальной build machine через L-Build workflow
gh workflow run "L-Build-All-Services.yml"

# 3. Развернуть на test окружение из локального registry
gh workflow run "L-Deploy and Verify.yml" \
  -f branch=feature/my-feature \
  -f environment=test \
  -f registry_source=local

# 4. Проверить работу (pull будет в 10-20x быстрее)
# 5. Если OK - собрать через GitHub и создать PR в develop
```

## Troubleshooting

### Проблема: Missing SSH tools in runner

**Симптомы:**
```
❌ ERROR: 'ssh' command not found in runner
❌ ERROR: 'sshpass' command not found in runner
❌ DEPLOYMENT FAILED: Missing required SSH tools
```

**Решение:**
1. Проверить что установка sshpass в шаге "Setup SSH and Environment" прошла успешно
2. Проверить логи установки: `sudo apt-get install -y sshpass`
3. Убедиться что используется правильный runner (ubuntu-latest)
4. Если проблема повторяется, использовать self-hosted runner

**Примечание:** С версии от 2025-10-29 workflow автоматически проверяет наличие SSH инструментов перед началом деплоя.

### Проблема: Target hosts unreachable

**Симптомы:**
```
⚠️  Vision Pi is NOT reachable via ICMP (ping)
❌ Vision Pi SSH port (22) is NOT accessible
❌ DEPLOYMENT FAILED: Target hosts unreachable
```

**Причины:**
- **GitHub Actions hosted runners** не могут достучаться до частных IP адресов (10.1.1.x)
- Raspberry Pi устройства находятся в локальной сети
- Устройства выключены или сеть недоступна
- Firewall блокирует соединения

**Решение:**

**Решение:**

**Этот workflow теперь всегда выполняется на self-hosted runner (с версии 2025-10-29):**

Workflow `L: Deploy and Verify` всегда использует self-hosted runner, так как GitHub hosted runners не имеют доступа к Raspberry Pi устройствам в локальной сети.

```bash
gh workflow run "L-Deploy and Verify.yml" \
  -f branch=develop \
  -f environment=staging \
  -f registry_source=local
```

**Настройка self-hosted runner:**

Если у вас еще нет self-hosted runner, настройте его:
```bash
# На машине в той же сети что и Raspberry Pi
# 1. Скачать GitHub Actions runner
curl -o actions-runner-linux-x64-2.319.1.tar.gz -L \
  https://github.com/actions/runner/releases/download/v2.319.1/actions-runner-linux-x64-2.319.1.tar.gz
tar xzf ./actions-runner-linux-x64-2.319.1.tar.gz

# 2. Настроить runner
./config.sh --url https://github.com/krikz/rob_box_project --token YOUR_TOKEN

# 3. Запустить как сервис
sudo ./svc.sh install
sudo ./svc.sh start
```

После настройки runner, workflow `L: Deploy and Verify` будет автоматически выполняться на нём.

**Примечание:** С версии от 2025-10-29 workflow:
- Различает проблемы с SSH инструментами и проблемы с сетевой доступностью
- Всегда выполняется на self-hosted runner (переименован с G- на L- префикс)
- Работает с любым источником образов (github/local/skip)

### Проблема: SSH connection failed

**Симптомы:**
```
Permission denied (publickey,password)
```

**Решение:**
- Проверить что Pi доступен в сети: `ping 10.1.1.21`
- Проверить что sshpass работает: `sshpass -p 'open' ssh ros2@10.1.1.21 'echo OK'`
- Убедиться что пароль 'open' правильный

### Проблема: Containers failed to start

**Симптомы:**
```
❌ 2 container(s) not running on Vision Pi
```

**Решение:**
1. Проверить логи workflow для деталей
2. SSH на Pi и проверить:
   ```bash
   ssh ros2@10.1.1.21
   cd ~/rob_box_project/docker/vision
   docker compose ps
   docker logs <failed-container>
   ```
3. Проверить автоматически созданный issue для рекомендаций

### Проблема: Images not found

**Симптомы:**
```
⚠️  Warning: Some images may not be available
```

**Решение:**
1. Проверить что образы собраны в GitHub Actions
2. Проверить что правильный IMAGE_TAG:
   - main → latest
   - develop → dev
   - feature/* → test
3. Проверить registry: `docker images | grep rob_box`

### Проблема: No ROS2 topics

**Симптомы:**
```
❌ No topics found (ROS2 may not be initialized yet)
```

**Решение:**
1. Подождать дольше (30 секунд может быть недостаточно)
2. Проверить Zenoh router: `docker logs zenoh-router`
3. Проверить что контейнеры запустились: `docker ps`
4. Вручную проверить топики:
   ```bash
   docker exec oak-d bash -c 'source /opt/ros/humble/setup.bash && ros2 topic list'
   ```

### Проблема: Workflow создает false positive issues

**Симптомы:**
- Issue создается но система работает
- Много WARNING но нет реальных проблем

**Решение:**
1. Проверить логи в workflow для деталей
2. Уточнить фильтры для критических ошибок
3. Добавить исключения для известных warning
4. Закрыть false positive issue с пометкой "wontfix"

## Best Practices

### 1. Всегда тестировать в staging

```bash
# ❌ ПЛОХО - сразу в production
gh workflow run ... -f branch=develop -f environment=production

# ✅ ХОРОШО - сначала staging
gh workflow run ... -f branch=develop -f environment=staging
# Проверить работу
gh workflow run ... -f branch=main -f environment=production
```

### 2. Использовать dry-run для новых веток

```bash
# ✅ ХОРОШО - сначала dry-run
gh workflow run ... -f branch=feature/new -f dry_run=true
# Проверить параметры
gh workflow run ... -f branch=feature/new
```

### 3. Мониторить workflow runs

```bash
# Следить за текущим run
gh run watch

# Проверить последние 5 runs
gh run list --workflow="L-Deploy and Verify.yml" --limit 5

# Посмотреть логи конкретного run
gh run view <run-id> --log
```

### 4. Не игнорировать warnings

- Даже если система работает, warnings могут привести к проблемам
- Проверять issues от @krikz и исправлять предупреждения
- Следить за трендами (увеличение warnings со временем)

### 5. Документировать изменения

После деплоя добавлять комментарий:

```bash
# В PR или issue
Deployed to production via workflow run #123
- All containers healthy
- ROS2 topics active
- No critical errors
- 2 warnings (known issue #456)
```

## Интеграция с CI/CD

Workflow `G: Deploy and Verify` дополняет существующий CI/CD:

```
Feature Branch → G: Auto-merge Feature to Develop
                       ↓ (build images)
                       ↓
                    Develop → G: Auto-merge to Main
                       ↓ (build images)
                       ↓
                     Main → G: Deploy and Verify ← Ручной запуск
                       ↓
                  Production Robot
```

**Преимущества:**
- CI/CD собирает образы автоматически
- Deploy workflow разворачивает вручную
- Полный контроль над production деплоем
- Автоматическая диагностика и issue creation

## Безопасность

### SSH Credentials

Workflow использует пароль `'open'` через sshpass.

**⚠️  ВАЖНО:**
- Пароль хардкоднут в workflow (не секрет)
- Pi находятся в локальной сети (10.1.1.x)
- Нет доступа из интернета

**Для production окружения рекомендуется:**
1. Использовать SSH ключи вместо паролей
2. Хранить ключи в GitHub Secrets
3. Настроить firewall на Pi

### Docker Registry Access

Workflow подтягивает образы из `ghcr.io/krikz/rob_box`.

**Требования:**
- Публичный registry (или настроенный доступ на Pi)
- Docker login на Pi (если private registry)

## Дополнительная информация

- **CI/CD Pipeline:** `docs/CI_CD_PIPELINE.md`
- **Docker Standards:** `docs/development/DOCKER_STANDARDS.md`
- **Deployment Guide:** `docs/deployment/VISION_PI_DEPLOYMENT.md`
- **Troubleshooting:** `docs/TROUBLESHOOTING.md`

---

**Документ создан:** 2025-10-28
**Версия workflow:** 1.0.0
**Автор:** GitHub Copilot
