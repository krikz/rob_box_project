# Registry Cleanup Guide

## Автоочистка registry (keep N)

`cleanup_registry.sh --keep N` удаляет старые версии образов, оставляя
последние N для каждого сервис-варианта:

```bash
cd ~/rob_box_project/docker/build
./scripts/cleanup_registry.sh --keep 5 --dry-run  # Просмотр (ничего не удаляет)
./scripts/cleanup_registry.sh --keep 5            # Удалить старые версии + GC
```

### Как это работает

1. Теги вида `voice-assistant-lyrical-dev-abc1234` группируются по
   сервис-варианту (отбрасывается sha-суффикс) → `voice-assistant-lyrical-dev`.
2. Внутри группы теги сортируются по времени создания образа (`created` из
   image config), удаляются все, кроме последних N.
3. Rolling-теги без sha-суффикса (`dev`, `latest`, `local`, `test`,
   `voice-assistant-lyrical-dev`) **никогда не удаляются** — они нужны для деплоя.
4. После удаления запускается `registry garbage-collect` для сборки blob'ов.

### Что чистка не удаляет никогда

- Плавающие теги (без sha-суффикса) и всё, на что они указывают (#3540).
- Образы релиза, на который указывает канал (#4375). Подписанный `release.yaml` называет образы по digest,
  а указатель канала (тег `dev`, `test`, `stable` в репозитории `krikz/rob_box/release`) двигает только
  `L: Build All Services`. Sha-теги сервиса плодит и `L: Build Single Service`: после N сборок одного
  сервиса образ из релиза канала стал бы N+1-м по счёту. Скрипт читает `release.yaml` под каждым указателем
  и не удаляет манифесты, названные в нём (строка `skip: … образ релиза канала dev → <релиз>`).
- Если указатель канала есть, а релиз под ним не читается (реестр ответил ошибкой), в этом запуске не
  удаляется ничего: что защищать, неизвестно.

Список каналов — переменная `RELEASE_CHANNELS` (по умолчанию `dev test stable rollback humble-final`),
репозиторий релизов — `RELEASE_REPO`. Режим `--all` защиту не применяет: это полный сброс реестра.

#### Ручные указатели: `rollback` и `humble-final` (#6302)

Каналы `dev`, `test`, `stable` двигает сборка. Но бывает релиз, который надо уметь скачать и после того, как
канал ушёл вперёд:

- `rollback` — точка возврата перед сменой дистрибутива ROS: релиз, который стоит на роботе. Выкатка отката
  спрашивает реестр о каждом образе своего набора (`docker compose pull --policy always`); образ изменившегося
  сервиса уходит из реестра через `--keep` сборок, и откат падает на шаге Pull, не дойдя до плат;
- `humble-final` — последний релиз на Humble, когда робот переведён окончательно.

Ставит их `scripts/build/release.py`, на сборочной машине из чекаута:

```bash
python3 scripts/build/release.py pointers --registry http://localhost:5000
python3 scripts/build/release.py point --release dev-a2c6e05-1548 --as rollback --registry http://localhost:5000
```

Имя релиза — из итога `L: Build All Services` (раздел «Release») или из `pointers`: релиз, на который смотрит
`dev` сразу после сборки, с которой робот выкачен. Под указатель кладётся тот же манифест, что и под имя
релиза: подпись и бандлы — те же блобы. Каналы сборки рукой не двигаются: `point` принимает только эти два имени.
Указатель живёт, пока его не переставят; уборка держит образы его релиза всё это время.

Проверка со стороны робота: `F: Update Robot`, action=`status` — в строке «Реестр» должно быть
`образы релиза в реестре: N из N`.

### Сборка мусора (#5938)

Сборка мусора идёт **каждый запуск** (не только когда удалены теги) и так:

1. Если за `GC_QUIET_MINUTES` (10) минут в реестр писали (`PUT`/`PATCH`/`POST` в журнале контейнера) — идёт
   сборка, сборка мусора ждёт тишины до `GC_WAIT_MINUTES` (60) минут, проверяя раз в `GC_QUIET_MINUTES`. Не
   дождалась — пропускается до следующего запуска (18.12.2026 так пропала ночь: в 04:00 МСК шла заливка).
   Значит, ночной запуск в 04:00 МСК может остановить реестр и позже, до ~05:10 МСК.
2. Реестр **останавливается** на время сборки мусора (`docker stop`), сборка мусора идёт отдельным контейнером
   того же образа (`docker run --volumes-from`), затем `docker start`. На работающем реестре сборка мусора
   удаляет слои образа, который заливают в эту минуту: манифеста ещё нет, слои ни на что не «помечены».
   Остановленный реестр заливку отклоняет — сборка падает явно, её перезапускают.
3. `--delete-untagged` включается, только если `scripts/registry_gc_guard.py` (читает хранилище, ничего не
   пишет) не нашёл, что он удалит зря:
   - дочерний манифест индекса (multi-arch), на который указывает тег (ошибка registry 2.8);
   - образ, названный по digest в релизе под указателем канала или в релизе, который сейчас скачивается целиком,
     если у образа не осталось тега.
   Указатели сторож берёт из той же `RELEASE_CHANNELS` с тем же умолчанием, что и уборка тегов: ручные
   `rollback` и `humble-final` для него — такие же указатели, как каналы сборки. Релиз под указателем держит
   и то, что от него осталось, когда один образ уже пропал; непрочитанный релиз под указателем флаг запрещает.
   Флаг удаляет прежние версии плавающих тегов (`*-buildcache`, `*-<дистрибутив>-dev`): без него они копятся вечно
   (16.12.2026: 3361 манифест, ~98 ГБ из 135 ГБ). `GC_DELETE_UNTAGGED=never` его выключает.
4. Полный вывод сборки мусора — `/tmp/cleanup_registry_gc.log` (`GC_LOG`); в журнал cron — итог и свободное место
   до/после.

Предпросмотр без изменений: `./scripts/cleanup_registry.sh --keep 5 --dry-run` печатает и вывод проверки
`--delete-untagged`. Отдельно: `python3 scripts/registry_gc_guard.py data/registry/docker/registry/v2`
(код 0 — можно, 3 — нельзя, 2 — хранилище не прочитано).

### Автоматическая очистка (cron)

Раз в сутки в 04:00 (`0 4 * * *`) cron запускает
`cleanup_registry.sh --keep 5`. Устанавливается идемпотентно в `setup.sh`.

Проверка:
```bash
crontab -l | grep cleanup_registry
tail -50 /tmp/cleanup_registry.log
du -sh data/registry
```

## Быстрое удаление образа из локального registry

### Использование скрипта

```bash
cd ~/rob_box_project/docker/build
./scripts/delete_image_from_registry.sh <имя-образа>
```

### Примеры

```bash
# Удалить все версии robot-state-publisher
./scripts/delete_image_from_registry.sh robot-state-publisher

# Удалить все версии voice-assistant
./scripts/delete_image_from_registry.sh voice-assistant

# Удалить все версии oak-d
./scripts/delete_image_from_registry.sh oak-d
```

### Что делает скрипт

1. ✅ Удаляет теги через Registry API
2. ✅ Останавливает registry контейнер
3. ✅ Удаляет директории тегов с файловой системы (через sudo)
4. ✅ Перезапускает registry
5. ✅ Запускает garbage collection
6. ✅ Удаляет локальные Docker образы
7. ✅ Чистит buildx cache
8. ✅ Проверяет результат

### После удаления

Образ готов к пересборке через:

**Вариант 1: Локальная сборка**
```bash
cd ~/rob_box_project
make build SERVICE=<имя-сервиса>
```

**Вариант 2: GitHub Actions**
- Открыть GitHub → Actions → "L: Build Single Service"
- Выбрать параметры:
  - Use workflow from: `develop`
  - branch: `develop`
  - pi_type: `main`, `sound`, `vision` или `base`
  - service: `имя-сервиса`

**Вариант 3: Полная пересборка одного Pi (main / sound / vision)**
```bash
# Один workflow на все Pi, Pi — вход `pi` (ADR-0159 PR-3)
gh workflow run "L-Build Pi Services.yml" --ref develop -f pi=main
gh workflow run "L-Build Pi Services.yml" --ref develop -f pi=sound
gh workflow run "L-Build Pi Services.yml" --ref develop -f pi=vision
```

## Ручная очистка (если скрипт не работает)

### Шаг 1: Остановить registry
```bash
cd ~/rob_box_project/docker/build
docker compose down build-registry
```

### Шаг 2: Найти директории тегов
```bash
find ./data/registry/docker/registry/v2/repositories/krikz/rob_box/_manifests/tags/ \
  -type d -name "*<имя-образа>*"
```

### Шаг 3: Удалить директории
```bash
sudo rm -rf ./data/registry/docker/registry/v2/repositories/krikz/rob_box/_manifests/tags/*<имя-образа>*
```

### Шаг 4: Перезапустить registry
```bash
docker compose up -d build-registry
```

### Шаг 5: Удалить локальные образы
```bash
docker images | grep <имя-образа> | awk '{print $1":"$2}' | xargs docker rmi -f
```

### Шаг 6: Очистить buildx cache
```bash
docker builder prune -f
```

## Проверка результата

### Проверить registry
```bash
curl -s http://localhost:5000/v2/krikz/rob_box/tags/list | jq -r '.tags[]' | grep <имя-образа>
```

Должен вернуть **пустой результат** (no matches).

### Проверить локальные образы
```bash
docker images | grep <имя-образа>
```

Должен вернуть **пустой результат** (no matches).

## Troubleshooting

### "Permission denied" при удалении директорий
**Решение:** Используйте `sudo rm -rf`

### Теги остаются в registry после API deletion
**Решение:** Используйте filesystem deletion (sudo rm -rf) после остановки registry

### Garbage collection не удаляет blob'ы
**Причина:** Это нормально - blob'ы могут использоваться другими образами

**Решение:** Запустить `cleanup_registry.sh --all` для полной очистки (удалит ВСЕ неиспользуемые blob'ы)

## См. также

- [cleanup_registry.sh](../scripts/cleanup_registry.sh) - Полная очистка registry (все неиспользуемые blob'ы)
- [Docker Build README](../README.md) - Общая документация build machine
- [Конвейер: от ветки до робота](../../../docs/CI_CD_PIPELINE.md) - Сборка и выкатка целиком
