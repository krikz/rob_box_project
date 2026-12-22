# Workflow репозитория

Что запускается само, что — только руками, и на какой машине. Весь путь от ветки до робота — в
[docs/CI_CD_PIPELINE.md](../../docs/CI_CD_PIPELINE.md).

Первая буква имени говорит, где идёт задание:

- **G** — раннеры GitHub. До робота и реестра сборочной машины им не дотянуться.
- **L** — свой раннер `[self-hosted, rob-box]` на сборочной машине: у неё реестр образов и сеть робота.
  Голосовой прогон идёт на отдельном раннере `e2e`.
- **B** — образ, в котором идут сами проверки; собирается на раннере GitHub.
- **F** — парк роботов (ADR-0168).

`codeql.yml` и `defender-for-devops.yml` созданы по шаблонам GitHub, буквы у них нет.

Столбец «Запуск» повторяет ключ `on:` файла: «PR» и «push» — события GitHub, «по часам» — расписание,
«вручную» — кнопка или `gh workflow run`, «вызов» — как часть другого workflow, «после другого» — когда
закончился названный workflow. Ветки и пути — в самом файле. Таблицы сверяет с файлами
`tests/unit/docs/test_workflows_readme.py`: новый workflow или новый триггер — правка строки здесь.

## Проверки

| Файл | Запуск | Что делает |
|---|---|---|
| `G-Lint Code.yml` | PR, push, вручную | Линтеры, сторожа из `scripts/lint/`, каталог `tests/unit` четырьмя долями. Идёт на каждом PR в develop |
| `G-Run Tests.yml` | PR, push, вручную | Тесты пакетов `src/` и скриптов. PR, где изменены только документы, пропускает |
| `G-Validate Docker Compose.yml` | PR, push, вручную | Разбирает compose-файлы плат и проверяет обязательные файлы |
| `G-Architecture Audit.yml` | PR, push, по часам, вручную | Собирает из кода узлы, топики и службы ROS 2 и сверяет с описью. Робота не видит |
| `G-Core-Cross-Check.yml` | PR, push, вручную | Тесты ядра диалога на файлах робота из этого PR |
| `G-Dialog-Core-Pin-Guard.yml` | PR, push, вручную | Ядро диалога приходит пакетом той версии, что названа в Dockerfile, и в нём есть всё, что импортирует робот |
| `G-Bridge-Protocol-Drift.yml` | PR, push, вручную | Протокол консоли на TypeScript совпадает с каталогом ядра |
| `G-Quest-Caddyfile-Contract.yml` | PR, push, вручную | HTTPS-адреса консоли смотрят в тот же порт, что слушает её сервер |
| `G-WebXR-gltf-verify.yml` | PR, push, вручную | 3D-модели консоли сжаты и открываются; типы и тесты клиента |
| `G-Check-Container-Status-Tests.yml` | PR, вручную | Тесты скриптов, которыми выкатка проверяет контейнеры и журналы |
| `G-Vision-Cold-Start-Tests.yml` | PR, вручную | Vision Pi поднимается после перезагрузки, даже если реестр недоступен (#2610) |
| `G-CC-Ref-Remote-Verify.yml` | по часам, вручную | Раз в сутки: issue, на которые ссылается `cc_budget_baseline.json`, открыты |
| `codeql.yml` | PR, push, по часам | Поиск уязвимостей CodeQL, только main |
| `defender-for-devops.yml` | PR, push, по часам | Поиск уязвимостей Microsoft Defender, только main |

## Сборка образов

| Файл | Запуск | Что делает |
|---|---|---|
| `L-Build-All-Services.yml` | вручную, вызов | Образы трёх плат, по входу `build_base_images` — и базовые. Файл назван через дефис, workflow — `L: Build All Services` |
| `L-Build Pi Services.yml` | вручную, вызов | Образы одной платы: `pi` — `main`, `sound` или `vision` |
| `L-Build Single Service.yml` | вручную | Одна служба и те, что стоят на её образе |
| `L-Build Base Images.yml` | вручную, вызов | Базовые образы: `ros2-zenoh`, `rtabmap`, `depthai`, `pcl` |
| `L-Build Msgs Image.yml` | вручную, вызов | Общий образ с сообщениями ROS 2, его берут остальные сборки |
| `L-Build Site Image.yml` | push, вручную | Консоль площадки `quest`, `linux/amd64`. Собирается сама, когда в develop меняются её файлы |
| `L-Build Zenoh Router.yml` | вручную | Роутер Zenoh для плат и площадки (ADR-0179) |
| `B-Build CI Image.yml` | push, вручную | Образ `rob-box-ci`, в котором идут `G: Run Tests` и `G: Lint Code` |

## Выкатка и робот

| Файл | Запуск | Что делает |
|---|---|---|
| `L-Deploy and Verify.yml` | вручную | Ставит образы и файлы ветки на три платы и проверяет, что всё поднялось |
| `L-E2E Voice Test.yml` | вручную | Голосовой прогон на живом роботе: проигрывает фразу или сценарий и сверяет ответ по журналам |
| `L-Architecture Audit.yml` | вручную | Снимает узлы и топики с живого робота и сверяет с описью |
| `L-Diagnose Runner Network.yml` | вручную | Сеть раннера: видит ли он платы и реестр |
| `F-Update-Robot.yml` | вручную | Парк (ADR-0168): `status` показывает версии роботов; обновление и откат ещё не подключены и завершаются ошибкой |

## Порядок в PR и issue

| Файл | Запуск | Что делает |
|---|---|---|
| `G-Auto-merge Feature to Develop.yml` | push | Открывает PR в develop для веток `feature/**`, `feat/**`, `copilot/**`. Сам ничего не вливает |
| `G-Auto-merge to Main.yml` | push | Держит открытым PR из develop в main. Вливает его владелец |
| `G-Auto-close Issues on Develop Merge.yml` | PR, вручную | После мёржа в develop закрывает issue, названные в PR словами `Closes`, `Fixes`, `Resolves` |
| `G-PR-Contract-Drift-Bot.yml` | после другого, вручную | Когда проверки PR красные, пишет в него, что чинить: код или отставшую ветку |

## Команды

Ветку задаёт `--ref`. Входы workflow — в его файле под `workflow_dispatch: inputs:`; незнакомый вход
GitHub отклоняет.

```bash
# собрать образы трёх плат
gh workflow run "L-Build-All-Services.yml" --ref develop

# собрать одну службу: ветка называется дважды
gh workflow run "L-Build Single Service.yml" --ref develop \
  -f branch=develop -f pi_type=sound -f service=voice-assistant

# проверить выкатку, ничего не меняя на платах
gh workflow run "L-Deploy and Verify.yml" --ref develop \
  -f environment=staging -f registry_source=local -f dry_run=true

# что идёт и чем кончилось
gh run list --workflow "L-Deploy and Verify.yml" --limit 5
gh run watch <номер запуска>
gh run view <номер запуска> --log-failed
```

Если `gh workflow run` отвечает HTTP 500, тот же запуск делает `scripts/dev/gh-workflow-dispatch.sh`.
Проверки можно прогнать у себя: `make lint`, `make ci WF="G-Run Tests"` —
[раздел «Локальный запуск проверок CI»](../../docs/CI_CD_PIPELINE.md#локальный-запуск-проверок-ci).

## Дальше

- [Конвейер целиком: сборка, теги, выкатка, откат](../../docs/CI_CD_PIPELINE.md)
- [Выкатка на платы: входы, шаги, разбор ошибок](../../docs/deployment/DEPLOYMENT_WORKFLOW.md)
- [Правила для Dockerfile и compose](../../docs/development/DOCKER_STANDARDS.md)
- [Правила веток, PR и проверок](../../AGENTS.md)
