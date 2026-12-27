# Конвейер: от ветки до робота

Как правка попадает на робота: ветка, проверки, сборка образов, выкатка, откат. Здесь — весь путь
и места, где легко ошибиться. Подробности каждого шага — в документах из таблицы.

| Вопрос | Где ответ |
|---|---|
| Какие есть workflow и что их запускает | [`.github/workflows/README.md`](../.github/workflows/README.md) |
| Выкатка на платы: входы, шаги, проверки, разбор ошибок | [`deployment/DEPLOYMENT_WORKFLOW.md`](deployment/DEPLOYMENT_WORKFLOW.md) |
| Как выкатывают, пока идут испытания ROS 2 Lyrical | [`runbooks/lyrical-first-trial.md`](runbooks/lyrical-first-trial.md), раздел 3.4 |
| Реестр образов: уборка, сроки хранения, возврат удалённого | [`docker/build/docs/REGISTRY_CLEANUP.md`](../docker/build/docs/REGISTRY_CLEANUP.md) |
| Сборочная машина и её раннер | [`docker/build/README.md`](../docker/build/README.md) |
| Правила для Dockerfile и compose | [`development/DOCKER_STANDARDS.md`](development/DOCKER_STANDARDS.md) |
| Правила веток и PR | [`AGENTS.md`](../AGENTS.md) |
| Порядок работы координатора | [`process/claude-coordinator-robot-flow.md`](process/claude-coordinator-robot-flow.md) |

```mermaid
flowchart TD
    branch["Ветка от свежего develop"] --> pr["Pull request в develop"]
    pr --> checks["Проверки G-*<br/>на раннерах GitHub"]
    checks -->|"зелёные, squash"| develop["develop"]
    develop -->|"вручную"| build["L: Build All Services<br/>или L: Build Single Service"]
    build --> registry["Реестр сборочной машины<br/>nav2-lyrical-dev-1a2b3c4"]
    build --> pins["Коммит CI в ту же ветку<br/>теги в .image-versions.dev"]
    registry --> deploy["L: Deploy and Verify<br/>вручную"]
    pins --> deploy
    deploy --> vision["Vision Pi"]
    vision --> sound["Sound Pi"]
    sound --> main_pi["Main Pi"]
    develop --> release["PR develop в main<br/>вливает владелец"]
```

## Ветка и PR

- Ветка — от свежего `origin/develop`, один PR — одна задача ([`AGENTS.md`](../AGENTS.md)).
- Для веток `feature/**`, `feat/**` и `copilot/**` PR в develop после пуша открывает
  `G: Auto-merge Feature to Develop`. Вливать он ничего не вливает, хотя так называется. Для остальных
  веток PR открывают руками.
- `G: Lint Code` идёт на каждом PR в develop, `G: Run Tests` — на каждом, где изменены не только
  документы. Остальные проверки включаются по путям, список — в `on:` самого файла.
- Вливают squash-ем при зелёных проверках. `Closes #N`, `Fixes #N` и `Resolves #N` в описании PR
  закрывают issue после мёржа (`G: Auto-close Issues on Develop Merge`), `Refs #N` — нет.
- `G: Auto-merge to Main` держит открытым PR из develop в main. Вливает его только владелец.

Мёрж в develop не собирает образы робота и ничего на него не ставит. Сами собираются только два
образа: консоль площадки (`L: Build Site Image`) и образ, в котором идут проверки (`B: Build CI Image`,
при правке `docker/ci/**`).

## Сборка образов

Образы собирают вручную, на сборочной машине (раннер `[self-hosted, rob-box]`), под `linux/arm64`.

```bash
# все три платы; вместе с базовыми образами — добавить -f build_base_images=true
gh workflow run "L-Build-All-Services.yml" --ref develop \
  -f triggered_by_agent=<кто> -f triggered_by_reason="<зачем>"

# одна плата
gh workflow run "L-Build Pi Services.yml" --ref develop -f pi=vision

# одна служба
gh workflow run "L-Build Single Service.yml" --ref develop \
  -f branch=develop -f pi_type=sound -f service=voice-assistant
```

Бывает, что `gh workflow run` отвечает HTTP 500. Тот же запуск через REST:

```bash
scripts/dev/gh-workflow-dispatch.sh "L-Build Pi Services.yml" develop pi=vision
```

Не запускайте сборку в 00:45–01:20 UTC. В 01:00 UTC начинается уборка реестра, на сборку мусора он
останавливается, и заливка в эту минуту падает.

Что делает сборка:

1. берёт из `docker/build-manifest.yaml` состав плат, порядок и аргументы;
2. кладёт образы в реестр сборочной машины, `localhost:5000/krikz/rob_box`. В GHCR образы служб больше
   не публикуются;
3. проверяет, что тег с коммитом есть в реестре, и записывает его в `docker/<плата>/.image-versions.<канал>`;
4. коммитит этот файл в ту же ветку: `ci: sound SHA tags → dev-1a2b3c4 [skip ci]`.

После трёх плат `L: Build All Services` сверяет, что во всех образах одна версия `rmw_zenoh`, и с develop
собирает подписанный релиз (ADR-0168). На выкатку релиз не влияет.

### Каналы и теги

| Ветка | Канал | Файл с тегами | Окружение выкатки |
|---|---|---|---|
| `main`, метка `v*` | `latest` | `.image-versions.latest` | `production` |
| `develop` | `dev` | `.image-versions.dev` | `staging` (по умолчанию) |
| `feature/*`, `feat/*`, `copilot/*` | `test` | `.image-versions.test` | `test` |
| остальные | `local` | нет | выкатить нельзя |

У каждого образа два тега. Тег канала, `nav2-lyrical-dev`, переезжает на свежую сборку. Тег с коммитом,
`nav2-lyrical-dev-1a2b3c4`, всегда называет один и тот же образ, и на робота едет он: строка
`VOICE_ASSISTANT_TAG=dev-1a2b3c4` из `docker/sound/.image-versions.dev` подставляется в compose:

```yaml
image: ${SERVICE_IMAGE_PREFIX}:voice-assistant-${ROS_DISTRO}-${VOICE_ASSISTANT_TAG:-${IMAGE_TAG}}
```

Исключение — `supercollider`: у него только тег канала, `supercollider-dev`.

### Одна служба

- Список служб — в поле `service` формы и в `make build-list`.
- Вместе со службой собираются те, что стоят на её образе: `voice-base` → `voice-assistant` →
  `supervisor`. Теги цепочки ложатся одним коммитом; если одна служба упала, не записывается ни один.
  Собирать `supervisor` отдельно после `voice-assistant` не нужно.
- `--ref` и `-f branch=` должны называть одну ветку, а у входа `branch` умолчание — `main`. Если ветки
  разные, служба с зависимыми не соберётся, а у службы без зависимых тег назовёт не тот коммит.
- `-f push_to_registry=false` не оставляет сборку цепочки на машине: теги канала
  (`voice-assistant-lyrical-dev`) всё равно уйдут в реестр, пропускаются только теги с коммитом и
  `.image-versions`.
- Нет базового образа — сначала он: `-f pi_type=base -f service=depthai`.
- Если сборка упала, workflow откроет issue; выключается входом `create_issue_on_failure=false`.
- Консоль площадки собирает `L: Build Site Image`, роутер Zenoh — `L: Build Zenoh Router`.

## Выкатка на робота

```bash
python scripts/robot_dev/deploy_gate.py pre <номер PR>
gh workflow run "L-Deploy and Verify.yml" --ref develop \
  -f environment=staging -f registry_source=local \
  -f triggered_by_agent=<кто> -f triggered_by_reason="<зачем>"
python scripts/robot_dev/deploy_gate.py post <коммит>
```

- Что выкатить, задаёт `--ref`: входа `branch` у этого workflow нет, с ним GitHub запуск отклонит. Файлы
  плат и теги берутся из коммита, с которого запустили.
- `registry_source` — всегда `local`, это и умолчание формы. `github` — GHCR, образов Lyrical там нет.
- `-f dry_run=true` на платы не ходит, но говорит, пройдёт ли выкатка: все ли образы лежат в реестре и
  собран ли `nav2` из тех же файлов, что поедут на плату.
- Две выкатки сразу workflow не остановит, поэтому перед запуском её объявляют на доске команды.
- Платы идут по очереди: Vision, Sound, Main. Пересоздаются только контейнеры, у которых что-то
  изменилось (`restart_scope=changed`).

**Пока идут испытания Lyrical, develop на робота не выкатывают.** Выкатывают ветку набора
`trial/lyrical-1a2b3c4` — исходник сборки и три коммита с тегами плат. Порядок, проверки и удержание
образов — в [runbook испытания](runbooks/lyrical-first-trial.md), раздел 3.4. На Main Pi лежит замок
`/etc/rob_box/deploy-freeze`: выкатку с веток, которых в нём нет, останавливает
`scripts/deploy/check_deploy_freeze.sh`.

### Код на роботе без сборки

`scripts/robot_dev/hotpatch.sh push` кладёт Python-пакеты из рабочей копии прямо в контейнер и
перезапускает его. `status` говорит, что залито, `logs` показывает журнал, `revert` возвращает контейнер
к образу. По умолчанию это контейнер `voice-assistant` на Sound Pi и пакет `rob_box_mcp_tools`, другие
задаются через `CONTAINER=`, `PACKAGES=` и `ROBOT=`. Правка живёт, пока контейнер не пересоздали. Пакеты
ядра диалога так не залить (#6428).

## Откат

- **Код** — `git revert` отдельным PR. `reset --hard` и `push --force` в develop и main нельзя.
- **Робот** — ветка на прежнем коммите и выкатка с неё:

  ```bash
  git push origin <коммит>:refs/heads/rollback/<имя>
  gh workflow run "L-Deploy and Verify.yml" --ref rollback/<имя> \
    -f environment=staging -f registry_source=local -f triggered_by_reason="откат: <что сломалось>"
  ```

  Пока идут испытания Lyrical, откат — выкатка предыдущей ветки `trial/lyrical-…` тем же порядком.
  Новую ветку `rollback/…` замок не пустит, пока её туда не впишут. Возврат на Humble — раздел 6 того же
  runbook.
- **Образы** — уборка реестра держит пять последних сборок каждой службы. Дольше лежат только релиз под
  указателем `rollback` и образы с тегом `hold-…` (`scripts/deploy/image_hold.sh`), подробности — в
  [`REGISTRY_CLEANUP.md`](../docker/build/docs/REGISTRY_CLEANUP.md).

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
make build-all                         # базы + три платы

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

### Локальный запуск проверок CI

```bash
make ci-list                           # какие workflow/job'ы можно гонять локально (runs-on: ubuntu-*)
make lint                              # G-Lint Code целиком
make audit                             # G-Architecture Audit (статическая часть)
make ci WF="G-Run Tests" JOB=unit-tests
make lint CI_FLAGS="-j python-lint --step 'CC-budget'"
make lint CI_FLAGS="--with-install"    # выполнить и шаги Install … (по умолчанию SKIP)
make lint CI_FLAGS="-j unit-tree-tests"                        # каталог tests/unit: обе доли подряд
make lint CI_FLAGS="-j unit-tree-tests --step 'доля 2 из 2'"   # одна доля каталога
```

Раннер печатает по каждому шагу PASS / FAIL / WARN (continue-on-error) / SKIP.
SKIP — это не «прошло»: `uses:`-шаги, шаги с `${{ }}` и `Install …` не
выполняются и так и помечаются. Self-hosted job'ы (сборка, деплой, робот)
раннер не трогает — для сборки есть `build.py`.

Job со `strategy.matrix` раннер исполняет по разу на каждое сочетание значений, по очереди:
`${{ matrix.<ключ> }}` в имени, `env:` и теле шага заменяется значением, сочетание названо в итоге
(`unit-tree-tests[shard=2]`). В CI такие job'ы идут разом, локально — подряд. Матрицу с `include`,
`exclude` или из выражения раннер не разворачивает: её шаги остаются SKIP.

Каталог `tests/unit` в CI идёт двумя долями, каждая в четыре потока (`pytest tests/unit --shard K/2
-n 4 --dist loadfile`, ключ `--shard` даёт `tests/unit/conftest.py`). Целиком, без долей: `python -m pytest tests/unit -o addopts=""`.
Доля файла считается от его пути; по времени доли выравнивает добавка `SHARD_SALT` в том же файле.
Подобрать её заново по журналам заданий долей: `python scripts/ci/unit_shard_balance.py <id заданий>`.

`act` по-прежнему можно запускать для проверки логики workflow (общий `.actrc`
удалён по ADR-0166: он ссылался на несуществующий workflow), но для повседневной
локальной проверки он не нужен.
