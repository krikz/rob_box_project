# CI/CD Pipeline Documentation

Автоматизированная система сборки и деплоя для rob_box_project.

## Документация

- **[Deployment Workflow Guide](deployment/DEPLOYMENT_WORKFLOW.md)** - Подробное руководство по automated deployment
- Этот документ - Overview CI/CD системы

## Архитектура Pipeline

```mermaid
%%{init: {'theme':'base', 'themeVariables': { 'primaryColor':'#e8f4f8','primaryTextColor':'#000','primaryBorderColor':'#2c5282','lineColor':'#2c5282','secondaryColor':'#f0f7ff','tertiaryColor':'#fff'}}}%%
flowchart TD
    A[Feature Branch<br/>feature/*] -->|push| B["GitHub Actions:<br/>G-Auto-merge Feature to Develop.yml<br/><br/>1. Detect changes vision/main/docs<br/>2. Build changed services<br/>3. Create PR to develop if success"]
    B -->|creates PR| C[Pull Request<br/>feature → develop]
    C -->|manual review & merge| D[Develop Branch<br/>develop]
    D -->|push| E["GitHub Actions:<br/>G-Auto-merge to Main.yml<br/><br/>1. Build ALL services<br/>2. Create PR to main if all success"]
    E -->|creates PR| F[Pull Request<br/>develop → main]
    F -->|manual review & merge| G[Main Branch<br/>main]
    G --> H[Docker Images Published<br/>ghcr.io/krikz/rob_box:*-humble-latest]
    
    style A fill:#e8f4f8,stroke:#2c5282,stroke-width:2px
    style B fill:#fff3cd,stroke:#856404,stroke-width:2px
    style C fill:#d4edda,stroke:#28a745,stroke-width:2px
    style D fill:#e8f4f8,stroke:#2c5282,stroke-width:2px
    style E fill:#fff3cd,stroke:#856404,stroke-width:2px
    style F fill:#d4edda,stroke:#28a745,stroke-width:2px
    style G fill:#e8f4f8,stroke:#2c5282,stroke-width:2px
    style H fill:#cce5ff,stroke:#004085,stroke-width:2px
```

## Workflows

### Naming Convention

Все workflows следуют единой схеме именования:

- **G-** prefix - GitHub Actions workflows (`runs-on: ubuntu-latest`)
  - Сборка на облачных runners GitHub
  - Публикация в `ghcr.io`
  - Медленнее, но не требует локальной инфраструктуры

- **L-** prefix - Local self-hosted runner workflows (`runs-on: self-hosted`)
  - Сборка на локальном build machine
  - Публикация в локальный registry (`localhost:5000`)
  - В 10-20x быстрее для Raspberry Pi
  - Требует настроенный build machine

**Примеры:**
- `L-Build Base Images.yml` - сборка базовых образов на GitHub Actions
- `L-Build Base Images.yml` - сборка базовых образов на локальном runner
- `L-Build-All-Services.yml` - полная сборка на GitHub Actions
- `L-Build-All-Services.yml` - полная сборка на локальном runner

### 1. Create PR Feature to Develop

**Файл:** `.github/workflows/G-Auto-merge Feature to Develop.yml`

**Триггер:**
```yaml
push:
  branches:
    - 'feature/**'
    - 'feat/**'
    - 'copilot/**'
```

**Логика:**
1. **Detect Changes** - определяет какие сервисы изменились
   - Vision Pi (`docker/vision/**`)
   - Main Pi (`docker/main/**`)
   - Documentation (`docs/**`)

2. **Conditional Build** - собирает только изменённые сервисы
   - `build-vision` - если изменились Vision Pi сервисы
   - `build-main` - если изменились Main Pi сервисы
   - Пропускает сборку если изменилась только документация

3. **Create Pull Request** - после успешной сборки
   - Проверяет, существует ли уже PR
   - Создаёт новый PR если его нет
   - Добавляет label `autobuild`
   - Включает информацию о собранных компонентах

**Результат:**
- Создаётся PR: feature ветка → `develop`
- Docker images: `*-humble-test`
- PR готов для ревью и ручного мерджа
- Feature ветка НЕ удаляется автоматически

### 2. Create PR Develop to Main

**Файл:** `.github/workflows/G-Auto-merge to Main.yml`

**Триггер:**
```yaml
push:
  branches:
    - develop
```

**Логика:**
1. **Build All Services** - собирает ВСЕ сервисы через `L-Build-All-Services.yml`
   - Base images (ros2-zenoh)
   - Vision Pi (oak-d, lslidar, apriltag, led-matrix, voice-assistant)
   - Main Pi (micro-ros-agent, zenoh-router)

2. **Create Pull Request** - если ВСЕ сборки успешны
   - Проверяет, существует ли уже PR
   - Создаёт новый PR если его нет
   - Добавляет labels `release` и `autobuild`
   - Включает полный список собранных сервисов

**Результат:**
- Создаётся PR: `develop` → `main`
- Docker images: `*-humble-dev` (для тестирования перед релизом)
- PR готов для ревью и ручного мерджа
- После мерджа в main будут созданы образы `*-humble-latest`

### 3–4. Build Pi Services (один workflow на три Pi)

**Файл:** `.github/workflows/L-Build Pi Services.yml` (ADR-0159 PR-3: заменил
`L-Build Vision Pi Services.yml` и `L-Build Main Pi Services.yml`)

**Вход `pi`:** `main` | `sound` | `vision`. Состав сборки, Dockerfile'ы и теги —
`pis.<pi>` в `docker/build-manifest.yaml`; сервисы с `depends_on` собираются
волнами (`build` → `build-wave-1` → `build-wave-2`), коммит тегов —
`ci: <pi> SHA tags → <тег>` в `docker/<pi>/.image-versions.*` (поле, объявленное
в нескольких Pi, например `PERCEPTION_TAG` в main и sound, пишется во все).

**Платформа:** `linux/arm64` (Raspberry Pi 5)
**Runner:** `self-hosted` (локальный build machine)

### 5. Build Base Images (GitHub Actions)

**Файл:** `.github/workflows/L-Build Base Images.yml`

**Образы:**
- `ros2-zenoh` - ROS 2 Humble + Zenoh middleware
- `rtabmap` - RTAB-Map base image
- `depthai` - DepthAI для OAK-D камеры
- `pcl` - Point Cloud Library для лидаров

**Платформа:** `linux/arm64` (Raspberry Pi 5)
**Runner:** `ubuntu-latest` (GitHub Actions)
**Registry:** `ghcr.io/krikz/rob_box_base`

### 6. Build All Services (GitHub Actions)

**Файл:** `.github/workflows/L-Build-All-Services.yml`

**Назначение:** Полная сборка всех образов проекта на GitHub Actions

**Вызывает workflows:**
- `L-Build Base Images.yml`
- `L-Build Pi Services.yml` ×3 (`pi: main`, `pi: sound`, `pi: vision`, параллельно)

**Триггеры:**
- `push` в ветку `main` (автоматически)
- `workflow_dispatch` (ручной запуск)
- `workflow_call` (вызов из других workflows)
- `schedule` (ночная сборка в 3:00 UTC)

### 7. Build Base Images (Local Runner)

**Файл:** `.github/workflows/L-Build Base Images.yml`

**Образы:**
- `ros2-zenoh` - ROS 2 Humble + Zenoh middleware
- `rtabmap` - RTAB-Map base image
- `depthai` - DepthAI для OAK-D камеры
- `pcl` - Point Cloud Library для лидаров

**Платформа:** `linux/arm64` (Raspberry Pi 5)
**Runner:** `self-hosted` (локальный build machine)
**Registry:** `localhost:5000/krikz/rob_box_base` + `ghcr.io/krikz/rob_box_base`
**Особенности:**
- Состав/теги — `docker/build-manifest.yaml` (`base_images`), сборка — composite
  `l-build-service` → `scripts/build/buildx_build.sh` (локально: `make build-base`)
- Использует локальный APT cache (`http://host.docker.internal:3142`)
- В 2-3x быстрее чем GitHub Actions
- Публикует в локальный registry для быстрого pull на Raspberry Pi

### 8–9. Build Pi Services (Local Runner)

См. п. 3–4: `L-Build Pi Services.yml` с входом `pi`.

### 10. Build All Services (Local Runner)

**Файл:** `.github/workflows/L-Build-All-Services.yml`

**Назначение:** Полная сборка всех образов на локальном build machine

**Вызывает workflows:**
- `L-Build Base Images.yml` (опционально, если `build_base_images=true`)
- `L-Build Pi Services.yml` ×3 (`pi: main`, `pi: sound`, `pi: vision`, параллельно)

**Триггеры:**
- `workflow_dispatch` (только ручной запуск)

**Inputs:**
- `build_base_images` (boolean, default: `false`) - собирать ли базовые образы
- `push_to_registry` (boolean, default: `true`) - публиковать ли в локальный registry

**Особенности:**
- В 10-20x быстрее для Raspberry Pi (локальный pull)
- Требует настроенный build machine с self-hosted runner

### 11. Build Single Service (Local Runner)

**Файл:** `.github/workflows/L-Build Single Service.yml`

**Назначение:** Оперативная сборка одного выбранного сервиса на локальном build machine

**Триггеры:**
- `workflow_dispatch` (только ручной запуск)

**Inputs:**
- `branch` (string, required) - ветка для сборки (например, `main`, `develop`, `feature/xyz`)
- `pi_type` (choice, required) - тип Pi: `main`, `sound`, `vision` или `base`
- `service` (string, required) - название сервиса для сборки
- `push_to_registry` (boolean, default: `true`) - публиковать ли в локальный registry
- `create_issue_on_failure` (boolean, default: `true`) - создавать GitHub issue при ошибке сборки

**Доступные сервисы:**

Main Pi:
- `robot-state-publisher` / `robot_state_publisher`
- `rtabmap`
- `twist-mux` / `twist_mux`
- `micro-ros-agent` / `micro_ros_agent`
- `ros2-control` / `ros2_control`
- `nav2`
- `lslidar`
- `perception`
- `zenoh-router`

Vision Pi:
- `oak-d`
- `led-matrix` / `led_matrix`
- `ceiling-camera`
- `voice-assistant` / `voice_assistant`
- `apriltag`
- `zenoh-router`

Base images:
- `ros2-zenoh`
- `rtabmap`
- `depthai`
- `pcl`

**Особенности:**
- Позволяет быстро пересобрать один конкретный образ без сборки всех сервисов
- Автоматически определяет все параметры сборки (Dockerfile, контекст, базовый образ) на основе выбранного сервиса
- Поддерживает выбор произвольной ветки для сборки
- Идеально для итеративной разработки и быстрого тестирования изменений
- Экономит время: сборка одного сервиса занимает 1-5 минут вместо 30-60 минут для всех сервисов
- Автоматически создает GitHub issue при ошибке сборки с детальной информацией
- При `push_to_registry: true` закрепляет собранный образ: кладёт в реестр тег `<docker_tag>-<sha>` и коммитит его
  в `docker/*/.image-versions.<docker_tag>` той ветки, из которой шла сборка (`ci: <образ> SHA tag → <тег>`).
  Следующий деплой ставит именно этот образ. Имя поля берётся из `docker/build-manifest.yaml`; базовые образы и
  сервисы без поля (`image_versions: false`) в `.image-versions` не пишутся. До #5264 этот шаг не выполнялся,
  и одиночная сборка до робота не доезжала
- Запускать с `--ref` той же ветки, что и вход `branch`: тег называется по коммиту запуска

**Пример использования:**
1. Открыть GitHub Actions в репозитории
2. Выбрать workflow "L: Build Single Service"
3. Нажать "Run workflow"
4. Заполнить параметры:
   - Branch: `develop`
   - Pi type: `vision`
   - Service: `voice-assistant`
   - Push to registry: `true`
   - Create issue on failure: `true`
5. Запустить workflow

### 12. Deploy and Verify (Manual Deployment)

**Файл:** `.github/workflows/L-Deploy and Verify.yml`

**Назначение:** Автоматизированный деплой и проверка работоспособности робота

**Триггер:**
- `workflow_dispatch` (только ручной запуск)

**Inputs:**
- `branch` - ветка для деплоя (main/develop/feature/test)
- `environment` - целевое окружение (production/staging/test)
- `registry_source` - источник Docker образов (skip/github/local)
- `dry_run` - сухой прогон без реального деплоя

**Процесс:**
1. SSH подключение к обоим Pi
2. Остановка контейнеров (`docker compose down`)
3. Обновление кода из выбранной ветки (`git pull`)
4. Загрузка свежих Docker образов (`docker compose pull`)
5. Запуск контейнеров (`docker compose up -d`)
6. Проверка здоровья контейнеров
7. Анализ логов на ошибки
8. Проверка ROS2 топиков
9. Автоматическое создание GitHub Issue при проблемах

**Issue Assignment:**
- Критические ошибки → @krikz (label: `bug`, `critical`, `deployment`)
- Предупреждения → @krikz (label: `bug`, `deployment`)

**Подробная документация:** См. [DEPLOYMENT_WORKFLOW.md](deployment/DEPLOYMENT_WORKFLOW.md)

## Docker Image Tags

### Tag Naming Convention

```
ghcr.io/krikz/rob_box:<service>-<distro>-<version>
```

**Примеры:**
- `ghcr.io/krikz/rob_box:voice-assistant-humble-latest`
- `ghcr.io/krikz/rob_box:voice-assistant-humble-dev`
- `ghcr.io/krikz/rob_box:voice-assistant-humble-test`
- `ghcr.io/krikz/rob_box:voice-assistant-humble-abc1234` (SHA)

### Tags по веткам

| Ветка | Tag | Описание | Env файл |
|-------|-----|----------|----------|
| `main` | `humble-latest` | Продакшн, стабильная версия | `.env.main` |
| `develop` | `humble-dev` | Development, тестирование | `.env.develop` |
| `feature/*` | `humble-test` | Feature testing | `.env.feature` |
| `release/X.X.X` | `humble-rc-X.X.X` | Release candidate | `.env.develop` + override |
| `hotfix/*` | `humble-hotfix-X.X.X` | Hotfix | `.env.main` + override |
| SHA commit | `humble-<sha>` | Специфичная версия | - |

### Автоматическое управление тегами

Docker-compose файлы теперь используют переменные окружения для определения тегов:

```yaml
services:
  voice-assistant:
    image: ${SERVICE_IMAGE_PREFIX}:voice-assistant-${ROS_DISTRO}-${IMAGE_TAG}
```

**Настройка тегов для текущей ветки:**

```bash
# Автоматически определить ветку и установить правильный IMAGE_TAG
source scripts/build/set-docker-tags.sh

# Или вручную установить нужный тег
export IMAGE_TAG=dev  # или latest, test, rc-1.0.0
```

**Готовые конфигурации в env файлах:**

- `docker/.env.main` → `IMAGE_TAG=latest` (production)
- `docker/.env.develop` → `IMAGE_TAG=dev` (development)
- `docker/.env.feature` → `IMAGE_TAG=test` (testing)

## Workflow для разработчика

### Создание новой фичи

```bash
# 1. Создать feature ветку от develop
git checkout develop
git pull origin develop
git checkout -b feature/my-awesome-feature

# 2. Разработка
# ... внести изменения ...

# 3. Коммит и push
git add .
git commit -m "feat: add awesome feature"
git push origin feature/my-awesome-feature

# 4. GitHub Actions автоматически:
#    - Соберёт изменённые сервисы
#    - Создаст Pull Request в develop
#    - PR будет помечен label 'autobuild'

# 5. После ревью:
#    - Проверить изменения в PR
#    - Сделать merge PR вручную через GitHub UI
#    - Удалить feature ветку (опционально)
```

**Результат:** Pull Request создан автоматически, но merge требует ручного подтверждения.

### Релиз в production

```bash
# 1. Убедиться что develop стабилен
# - Протестировать на реальном железе
# - Проверить все сервисы

# 2. Merge всех feature PRs в develop
#    - Проверить что все PR прошли ревью
#    - Сделать merge через GitHub UI

# 3. Push в develop (если изменения были локальные)
git checkout develop
git pull
git push origin develop

# 4. GitHub Actions автоматически:
#    - Соберёт ВСЕ сервисы
#    - Создаст Pull Request в main
#    - PR будет помечен labels 'release' и 'autobuild'

# 5. Перед релизом:
#    - Проверить PR develop → main
#    - Протестировать образы с тегом -dev
#    - Убедиться что всё готово к продакшн

# 6. Сделать merge PR вручную через GitHub UI
#    - Это запустит сборку образов с тегом -latest
```

**Результат:** Pull Request создан автоматически, но merge в main требует ручного подтверждения перед релизом.

### Hotfix

```bash
# 1. Создать hotfix ветку от main
git checkout main
git pull origin main
git checkout -b hotfix/critical-fix

# 2. Исправление
# ... внести изменения ...

# 3. Коммит и push
git add .
git commit -m "fix: critical bug"
git push origin hotfix/critical-fix

# 4. Создать PR в main вручную
# 5. После мерджа в main - cherry-pick в develop
git checkout develop
git cherry-pick <commit-hash>
git push origin develop
```

## Ручное управление

### Управление Pull Requests

После успешной сборки автоматически создаются PRs, которые нужно мерджить вручную:

**Feature → Develop:**
1. Перейти в GitHub → Pull Requests
2. Найти PR с label `autobuild`
3. Проверить изменения
4. Нажать "Merge pull request"
5. Опционально удалить feature ветку

**Develop → Main:**
1. Перейти в GitHub → Pull Requests
2. Найти PR с labels `release` и `autobuild`
3. Проверить все изменения с последнего релиза
4. Протестировать образы с тегом `-dev`
5. Нажать "Merge pull request" когда готово к релизу

### Отключить автоматическое создание PR

Если нужно отключить автоматическое создание PR, закомментировать trigger в workflow:

```yaml
# Отключить создание PR для feature веток
on:
  push:
    branches:
      - 'DISABLED-feature/**'  # Добавить DISABLED-
```

### Ручной trigger сборки

```bash
# Через GitHub CLI
gh workflow run "L-Build Pi Services.yml" --ref develop -f pi=vision

# Или через web interface
# GitHub → Actions → L: Build Pi Services → Run workflow (выбрать pi)
```

### Откат изменений

```bash
# Откатить develop к предыдущему коммиту
git checkout develop
git reset --hard HEAD~1
git push origin develop --force

# Откатить main (ОСТОРОЖНО!)
git checkout main
git reset --hard <commit-hash>
git push origin main --force

# Лучше создать revert commit
git checkout main
git revert <bad-commit-hash>
git push origin main
```

## Мониторинг Pipeline

### GitHub Actions UI

1. Перейти на GitHub → Actions
2. Выбрать workflow
3. Просмотреть историю запусков
4. Проверить логи

### Уведомления

Настроить GitHub Notifications:
- Settings → Notifications
- Watch repository
- Custom: Actions

### Статусы

Проверить статус сборки:
```bash
# Через GitHub CLI
gh run list --workflow="L-Build Pi Services.yml"

# Последний статус
gh run view --log
```

## Troubleshooting

### Feature ветка не создаёт PR

**Причины:**
1. Сборка упала - проверить логи в Actions
2. PR уже существует для этой ветки
3. Workflow disabled - проверить `.github/workflows/`

**Решение:**
```bash
# Проверить логи workflow
gh run list --workflow="G-Auto-merge Feature to Develop.yml"

# Создать PR вручную если нужно
gh pr create --base develop --head feature/my-feature \
  --title "feat: my feature" \
  --body "Manual PR creation"
```

### Develop не создаёт PR в main

**Причины:**
1. Хотя бы одна сборка упала - все сервисы должны собираться
2. PR уже существует
3. Workflow не запустился

**Решение:**
```bash
# Проверить что всё собирается
gh workflow run "L-Build-All-Services.yml" --ref develop

# Проверить статус
gh run list --workflow="G-Auto-merge to Main.yml"

# Создать PR вручную если нужно
gh pr create --base main --head develop \
  --title "chore: release to main" \
  --body "Manual release PR"
```

### PR создан но не мерджится автоматически

**Это нормальное поведение!** После изменений workflow больше НЕ делает автоматический merge.

**Действия:**
1. Перейти в GitHub UI
2. Найти созданный PR
3. Проверить изменения
4. Сделать merge вручную когда готово

### Docker образы не публикуются

**Причины:**
1. Нет прав на ghcr.io
2. Сборка упала
3. Wrong platform (должен быть linux/arm64)

**Решение:**
```bash
# Проверить секреты
gh secret list

# Проверить permissions в workflow
# permissions:
#   contents: read
#   packages: write
```

### Неправильные теги Docker образов

**Проблема:** docker-compose использует `-latest` образы вместо `-dev` или `-test`

**Решение:**
```bash
# Автоматическая настройка на основе текущей ветки
cd /path/to/rob_box_project
source scripts/build/set-docker-tags.sh

# Проверить что IMAGE_TAG установлен правильно
echo $IMAGE_TAG

# Или вручную установить нужный тег
export IMAGE_TAG=dev
```

## Локальная разработка и сборка

### Единый подход: CI и локально — один и тот же код

С run [36351952819](https://github.com/krikz/rob_box_project/actions/runs/36351952819)
(L-Build Base Images упал за 0 секунд: `host-gateway is not supported by the
docker-container driver`) сборка и анализ устроены так, что у каждой операции
ровно одна реализация, и её зовут и workflow, и человек/агент на своей машине:

```
docker/build-manifest.yaml            что собирать: сервисы (pis.*) + базы (base_images)
  └─ scripts/ci/gen_build_matrix.py   теги / build-args / source_hash / pre_build
       └─ scripts/build/buildx_build.sh   КАК собирать: buildx-билдер (--builder, без
                                          `buildx use`), host-gateway → IP шлюза,
                                          registry-кеш, --load + push только localhost:5000
CI:      .github/actions/l-build-service  → buildx_build.sh   (все L-Build workflow)
Локально: scripts/build/build.py          → buildx_build.sh
```

Проверки (lint/тесты/аудит) не копируются в скрипты: `scripts/ci/run_workflow_job.py`
исполняет `run:`-шаги прямо из `.github/workflows/*.yml` в текущем чекауте.

### Локальная сборка Docker образов

```bash
make build-list                        # что можно собрать (из манифеста)
make build-base                        # 4 базы (pcl после ros2-zenoh); BASE=depthai — одну
make build SERVICE=voice-assistant     # один сервис (Pi определяется сам)
make build PI=vision                   # все сервисы Pi
make build-all                         # базы + оба Pi

# флаги — через BUILD_FLAGS (или напрямую scripts/build/build.py --help):
make build SERVICE=oak-d BUILD_FLAGS="--dry-run"              # показать BUILD_*, не собирать
make build SERVICE=oak-d BUILD_FLAGS="--platform linux/amd64 --no-push"
make build-base BUILD_FLAGS="--no-cache"                      # = force_rebuild в CI
```

- Тег по умолчанию `local` (`--docker-tag dev|test|latest` — как в CI).
- Сервисы собираются `FROM localhost:5000/krikz/rob_box_base:*`, а docker-container
  билдер берёт `FROM` из registry, не из локального daemon. Поэтому, если
  `localhost:5000` отвечает, push в него включён по умолчанию (`--push`/`--no-push` — явно).
  Registry, если его нет: `docker run -d -p 5000:5000 --restart=always --name registry registry:2`.
- Сборка `linux/arm64` на x86_64 требует binfmt:
  `docker run --privileged --rm tonistiigi/binfmt --install arm64`.
- `scripts/build/local-build.sh` оставлен как шим со старым интерфейсом → `build.py`.

### Локальный запуск проверок CI

```bash
make ci-list                           # какие workflow/job'ы можно гонять локально (runs-on: ubuntu-*)
make lint                              # G-Lint Code целиком
make audit                             # G-Architecture Audit (статическая часть)
make ci WF="G-Run Tests" JOB=unit-tests
make lint CI_FLAGS="-j python-lint --step 'CC-budget'"
make lint CI_FLAGS="--with-install"    # выполнить и шаги Install … (по умолчанию SKIP)
make lint CI_FLAGS="-j unit-tree-tests"                        # каталог tests/unit: четыре доли подряд
make lint CI_FLAGS="-j unit-tree-tests --step 'доля 2 из 4'"   # одна доля каталога
```

Раннер печатает по каждому шагу PASS / FAIL / WARN (continue-on-error) / SKIP.
SKIP — это не «прошло»: `uses:`-шаги, шаги с `${{ }}` и `Install …` не
выполняются и так и помечаются. Self-hosted job'ы (сборка, деплой, робот)
раннер не трогает — для сборки есть `build.py`.

Job со `strategy.matrix` раннер исполняет по разу на каждое сочетание значений, по очереди:
`${{ matrix.<ключ> }}` в имени, `env:` и теле шага заменяется значением, сочетание названо в итоге
(`unit-tree-tests[shard=2]`). В CI такие job'ы идут разом, локально — подряд. Матрицу с `include`,
`exclude` или из выражения раннер не разворачивает: её шаги остаются SKIP.

Каталог `tests/unit` в CI идёт четырьмя долями (`pytest tests/unit --shard K/4`, ключ даёт
`tests/unit/conftest.py`). Целиком, без долей: `python -m pytest tests/unit -o addopts=""`.
Доля файла считается от его пути; по времени доли выравнивает добавка `SHARD_SALT` в том же файле.
Подобрать её заново по журналам заданий долей: `python scripts/ci/unit_shard_balance.py <id заданий>`.

`act` по-прежнему можно запускать для проверки логики workflow (общий `.actrc`
удалён по ADR-0166: он ссылался на несуществующий workflow), но для повседневной
локальной проверки он не нужен.

### Быстрая итерация при разработке

**Сценарий 1: Разработка на x86_64, деплой на Raspberry Pi**

```bash
# 1. Настроить теги для текущей ветки
source scripts/build/set-docker-tags.sh

# 2. Собрать образ для x86_64 (быстрая разработка)
make build SERVICE=voice-assistant BUILD_FLAGS="--platform linux/amd64 --no-push"

# 3. Протестировать локально
cd docker/sound   # голосовой стек на Sound Pi (ADR-0159)
IMAGE_TAG=local docker-compose up voice-assistant

# 4. Запушить изменения - GitHub Actions соберёт для ARM64
git add .
git commit -m "feat: update voice assistant"
git push

# 5. Через ~10 минут образ с правильным тегом будет на ghcr.io
# 6. На Raspberry Pi выполнить:
ssh ros2@10.1.1.22   # Sound Pi
cd ~/rob_box_project/docker/sound
source ../../scripts/set-docker-tags.sh
docker-compose pull voice-assistant
docker-compose up -d voice-assistant
```

**Сценарий 2: Разработка непосредственно на Raspberry Pi**

```bash
# 1. SSH на Raspberry Pi (Sound Pi — там voice-assistant)
ssh ros2@10.1.1.22

# 2. Перейти в проект
cd ~/rob_box_project

# 3. Настроить теги
source scripts/build/set-docker-tags.sh

# 4. Собрать образ локально (нативный ARM64)
make build SERVICE=voice-assistant

# 5. Запустить
cd docker/sound
IMAGE_TAG=local docker-compose up -d voice-assistant

# 6. Проверить логи
docker logs -f voice-assistant
```

### Переключение между окружениями

```bash
# Production (main branch images)
source scripts/build/set-docker-tags.sh  # автоматически определит main
cd docker/vision && docker-compose pull && docker-compose up -d

# Development (develop branch images)
export IMAGE_TAG=dev
cd docker/vision && docker-compose pull && docker-compose up -d

# Local testing (locally built images)
export IMAGE_TAG=local
cd docker/vision && docker-compose up -d

# Specific version
export IMAGE_TAG=rc-1.0.0
cd docker/vision && docker-compose pull && docker-compose up -d
```

## Best Practices

1. **Feature ветки:**
   - Короткие имена: `feature/voice-assistant`, `feat/led-fix`
   - Одна фича - одна ветка
   - Регулярно rebase на develop

2. **Коммиты:**
   - Conventional commits: `feat:`, `fix:`, `docs:`, `refactor:`
   - Описательные сообщения
   - Один логический change на коммит

3. **Тестирование:**
   - Тестировать локально перед push
   - Использовать `-dev` образы для staging
   - Проверять на реальном железе перед main

4. **Деплой:**
   - Develop → staging/testing
   - Main → production
   - Rollback через release tags

## Build Machine Infrastructure (Локальная сборка)

### Обзор

**Проблема:** Сборка образов на GitHub Actions и загрузка на Raspberry Pi через интернет занимает 25-35 минут.

**Решение:** Build machine в локальной сети (10.1.1.x) с:
- GitHub Actions self-hosted runner (локальная сборка)
- Docker Registry (локальное хранилище образов)
- APT Cacher NG (кэш пакетов)

**Результат:** Обновление Raspberry Pi занимает 3-5 минут (10-20x быстрее).

### Архитектура с Build Machine

```
┌─────────────────────────────────────────────────────────┐
│ GitHub Repository                                       │
│ (код, workflows, issues)                                │
└────────┬────────────────────────────────────────────────┘
         │
         ▼
┌─────────────────────────────────────────────────────────┐
│ Build Machine (10.1.1.5) - Локальная сеть              │
│                                                         │
│ ┌──────────────────┐  ┌──────────────┐  ┌────────────┐│
│ │ GitHub Runner    │  │ Registry     │  │ APT Cache  ││
│ │ (self-hosted)    │  │ :5000        │  │ :3142      ││
│ │ - Builds locally │  │ - Fast pull  │  │ - Cached   ││
│ │ - Uses APT cache │  │ - No internet│  │   packages ││
│ └────────┬─────────┘  └──────┬───────┘  └────────────┘│
└──────────┼────────────────────┼─────────────────────────┘
           │                    │
           ├────────────────────┤
           │                    │
   ┌───────▼─────┐      ┌───────▼─────┐
   │ Main Pi     │      │ Vision Pi   │
   │ 10.1.1.20   │      │ 10.1.1.21   │
   │ pull: 30sec │      │ pull: 30sec │
   └─────────────┘      └─────────────┘
```

### Установка Build Machine

```bash
# 1. На build machine
git clone https://github.com/krikz/rob_box_project.git
cd rob_box_project/docker/build

# 2. Настройка GitHub токена
cp .env.secrets.example .env.secrets
nano .env.secrets  # Добавить GITHUB_TOKEN

# 3. Запуск инфраструктуры
./scripts/setup.sh

# 3.1. Для x86_64: настроить QEMU для кросс-компиляции
# sudo apt-get install -y qemu-user-static binfmt-support
# docker run --rm --privileged multiarch/qemu-user-static --reset -p yes
# docker buildx create --name multiarch --driver docker-container --use

# 4. Проверка
./scripts/check_status.sh
```

**Документация:** `docker/build/README.md`, `docker/build/QUICKSTART.md`

**Примечание:** Build machine может работать на x86_64 или ARM64. На x86_64 образы кросс-компилируются через QEMU (медленнее, но всё равно быстрее GitHub Actions).

### Настройка Raspberry Pi для Build Machine

```bash
# На каждом Raspberry Pi
BUILD_MACHINE_IP=10.1.1.5 ./configure_raspberry_pi.sh
```

Скрипт настроит:
- Docker для pull из локального registry
- APT для использования локального кэша

### Использование в CI/CD

#### Вариант 1: Self-Hosted Runner (рекомендуется)

Измените workflow для использования self-hosted runner:

```yaml
# Актуальный пайплайн уже так и устроен: отдельного job'а на сервис
# (вроде build-oak-d) нет, все сервисы Vision/Main Pi собираются одним
# matrix-job'ом `build` через composite .github/actions/l-build-service,
# состав задаёт docker/build-manifest.yaml. Ниже — принцип на примере
# одного сервиса.
jobs:
  build-<service>:
    runs-on: self-hosted  # ← было: ubuntu-latest
    
    steps:
      - name: Build Docker image
        uses: docker/build-push-action@v5
        with:
          # Сборка происходит локально на build machine
          # APT cache используется автоматически
          # Результат попадает в локальный registry
```

**Преимущества:**
- ✅ 10-20x быстрее pull на Raspberry Pi
- ✅ 3-5x быстрее сборка (APT cache)
- ✅ Работает без интернета
- ✅ Экономия трафика

#### Вариант 2: Hybrid (GitHub + Local Registry)

Оставить сборку на GitHub Actions, но дублировать в локальный registry:

```yaml
jobs:
  build-<service>:
    runs-on: ubuntu-latest  # Сборка на GitHub

    steps:
      - name: Build and push to ghcr.io
        uses: docker/build-push-action@v5
        with:
          push: true
          tags: ghcr.io/krikz/rob_box:<service>-humble-latest

      # Дополнительно: копирование в локальный registry
      - name: Copy to local registry
        if: github.ref == 'refs/heads/main'
        run: |
          # Выполнится на build machine через self-hosted runner
          docker pull ghcr.io/krikz/rob_box:<service>-humble-latest
          docker tag ghcr.io/krikz/rob_box:<service>-humble-latest \
                     10.1.1.5:5000/krikz/rob_box:<service>-humble-latest
          docker push 10.1.1.5:5000/krikz/rob_box:<service>-humble-latest
```

### Мониторинг Build Machine

```bash
# Статус сервисов
cd ~/rob_box_project/docker/build
./scripts/check_status.sh

# Логи GitHub runner
docker logs -f build-github-runner

# Образы в registry
curl http://10.1.1.5:5000/v2/_catalog | jq

# Статистика APT cache
curl http://10.1.1.5:3142/acng-report.html

# Веб-интерфейсы
open http://10.1.1.5:8080  # Registry UI
open http://10.1.1.5:3142  # APT Cache Report
```

### Сравнение производительности

| Операция | GitHub Actions | Build Machine | Ускорение |
|----------|----------------|---------------|-----------|
| Сборка образа (1GB) | 15-20 мин | 5-8 мин | **2-3x** |
| Pull на Pi (1GB) | 10-15 мин | 30-60 сек | **10-20x** |
| Полное обновление | 25-35 мин | 3-5 мин | **7-10x** |

### Troubleshooting

**Runner не запускается:**
```bash
docker logs build-github-runner
# Проверить GITHUB_TOKEN в .env.secrets
```

**Raspberry Pi не может pull:**
```bash
# На Pi проверить конфигурацию
cat /etc/docker/daemon.json
sudo systemctl restart docker
```

**APT cache не работает:**
```bash
# На Pi проверить proxy
cat /etc/apt/apt.conf.d/02proxy
# Должно быть: Acquire::http::Proxy "http://10.1.1.5:3142";
```

### Maintenance

```bash
# Обновление build machine
./scripts/update_and_restart.sh

# Очистка старых образов (оставить 5 последних версий каждого сервиса)
./scripts/cleanup_registry.sh --keep 5 --dry-run  # Просмотр
./scripts/cleanup_registry.sh --keep 5            # Удаление старых версий + GC
./scripts/cleanup_registry.sh --all               # Полный сброс (осторожно!)

# Автоочистка: cron раз в сутки в 04:00 (устанавливается в setup.sh)
crontab -l | grep cleanup_registry
tail -50 /tmp/cleanup_registry.log

# Очистка APT cache (освобождение места)
docker exec build-apt-cache rm -rf /var/cache/apt-cacher-ng/*
```

## Дополнительная информация

- **Docker README:** `docker/vision/README.md`
- **Deployment Guide:** `docs/deployment/VISION_PI_DEPLOYMENT.md`
- **Architecture:** `docs/ARCHITECTURE.md`
- **Build Machine:** `docker/build/README.md`, `docker/build/QUICKSTART.md`
