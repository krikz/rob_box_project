# Hotfix & Tag-Handling Procedures

Этот документ фиксирует операционные процедуры для CI/CD релизного трека rob_box.
Создан как сопровождение к фиксу #1041 (DOCKER_TAG mapping для git tags).

## DOCKER_TAG mapping (issue #1041)

`L-Build Pi Services.yml` (вход `pi`) определяют
`DOCKER_TAG` по `GITHUB_REF_TYPE` + `GITHUB_REF_NAME`:

| Source ref                        | DOCKER_TAG |
|-----------------------------------|------------|
| `refs/tags/vX.Y.Z-N-<sha>-<dist>-rcN` | `latest` |
| `refs/heads/main`                 | `latest`   |
| `refs/heads/develop`              | `dev`      |
| `refs/heads/{feature,feat,copilot,z-{e2e},z-{agent}}/*` | `test` |
| любая другая branch               | `local`    |

**Почему tag-detection явный, а не через `BRANCH_NAME`:** для git tag
`GITHUB_REF = refs/tags/v1.0.0-...`, после `strip refs/heads/` остаётся
`refs/tags/v1.0.0-...`, что не матчит ни одну ветку и падает в else →
`DOCKER_TAG=local`. Файлы `.image-versions.local` в репо не существуют
(есть только `.dev`/`.latest`/`.test`), поэтому build падал с warning
`docker/vision/.image-versions.local not found`. Полный список
`.image-versions.*` репозитория — это `.dev` и `.latest` (`.test` создаётся
runtime-скиптами).

**Согласованность с L-Deploy and Verify.yml:** release-деплой уже использует
`IMAGE_TAG=latest` для production. Поэтому `v*` → `latest` — это одна точка
истины, а не новая "release-ветка".

**SHA-теги в текущей ветке:** SHA-теги `.image-versions.*` коммитятся напрямую
в ветку, на которой запущен build (`develop` для разработки, `feature/*` для
тестов, `main` для production) через job `update-image-versions` в
`L-Build Pi Services.yml` и шаг `Tag with SHA and update .image-versions` в
`L-Build Single Service.yml` (#5264) →
`scripts/ci/push-image-versions.sh` (retry+rebase+timeout). Per-service ветки
`ci/image-visions-main/-vision` НЕ используются (был реверт в #1244, см. §ADR-0094).
Это устраняет класс конфликтов при local-деплое (деплой читает файл из
текущей ветки, отдельную `ci/image-versions-*` не чекаутит), но создаёт риск
phantom env-переменных — см. ADR-0094 §1.4 и
`scripts/ci/check_image_versions_usage.sh`. С 17.11.2026 (issue #4763) деплой
source'ит этот файл и при `registry_source=local`: SHA-тег сборка пушит в
local registry до записи в файл.

## Backfill для уже-прошедших релиз-тегов

Релиз `v1.0.0-1-2ce5de92-humble-rc1` был собран ДО этого фикса — без
`.image-versions.local`. Сборка не падала (warning), но и SHA-теги для
vision-сервисов в `ci/image-versions` тоже не были закоммичены (build упал
на стадии `commit image-versions`).

### Как восстановить SHA-теги после-фактум

1. По артефактам workflow run `L-Build Pi Services` для тега
   `v1.0.0-1-2ce5de92-humble-rc1` (run_id из #1041, например 31152997328)
   достать SHA каждого сервиса из собранных docker images:

   ```bash
   # self-hosted runner, где проходил build
   docker images --format '{{.Repository}}:{{.Tag}} {{.ID}}' \
     | grep 'rob_box/vision-.*-humble-latest' \
     | awk '{print $1, $3}'
   ```

2. Рассчитать короткие SHA (7 символов) и записать в
   `docker/vision/.image-versions.latest` в ветке `ci/image-versions`:

   ```bash
   git fetch origin ci/image-versions
   git checkout ci/image-versions
   # обновить docker/vision/.image-versions.latest
   git commit -m "ci: vision SHA tags → v1.0.0-1-<sha> [skip ci]"
   git push origin ci/image-versions
   ```

3. Прогнать `L-Build Pi Services` (`-f pi=vision`, `sound`, `main`) с `--ref v1.0.0-1-2ce5de92-humble-rc1`
   повторно — теперь workflow корректно определит `DOCKER_TAG=latest`, найдёт
   `.image-versions.latest` и сам обновит SHA-теги.

### После фикса

Следующий релиз (`v1.0.0-2-<build>-humble-rc1`) этим мануалом пользоваться
не должен — фикс `GITHUB_REF_TYPE=tag` уже в `L-Build Pi Services.yml`
(ранее L-Build Vision/Main Pi Services, merged в develop).

## Preventative checklist для CI-workflow изменений

Перед merge любого изменения в `.github/workflows/L-Build * Services.yml`:

- [ ] `DOCKER_TAG` mapping всё ещё соответствует таблице выше
- [ ] Если добавлен новый branch-prefix в `DOCKER_TAG=test` — добавить его
      в ОБА файла (Vision Pi и Main Pi), иначе асимметрия
- [ ] Если меняется `.image-versions.*` flow — учитывать, что SHA-теги идут
      в **текущую ветку build'а** (develop / feature/* / main), а НЕ в
      `ci/image-visions-*` (отменено в #1244, см. ADR-0094 §1.2)
- [ ] При удалении сервиса `docker/<component>/<service>/` — **удалить
      соответствующий `*_TAG`** из `.image-versions.{dev,test,latest}`
      (полуавтомат: `scripts/ci/check_image_versions_usage.sh` подсвечивает
      phantom-теги в CI, удаление — ручное, ADR-0094 §3.3)
- [ ] Прогон workflow в `workflow_dispatch` с реальным release-тегом
      (`v*`) для smoke-test, прежде чем закрывать задачу

## Связанные ADR

- ADR-0014 — merge-gate требует e2e-доклад в issue перед `kanban complete`
- ADR-0015 — naming convention веток (z-{agent}/*, z-{e2e}/*, copilot/*)
- **ADR-0094** — фиксация текущего `.image-versions.*` flow (SHA-теги в текущую
  ветку через `update-image-versions` job build-workflow) + lint-чекер phantom
  env-переменных (`scripts/ci/check_image_versions_usage.sh`). Заменяет
  утерянный при renumber ADR-0031 (PR #1662).
- c873f479 (#1142) — SHA-теги в отдельную ветку ci/image-visions (отменено в #1244)
- 98de836a (#1244) — реверт, SHA-теги снова в текущей ветке (per-service ci/image-visions-* не работают при local-деплое)
- d417b722 (#1139) — retry+rebase push в текущую ветку (race main↔vision на одном develop)
- `scripts/ci/push-image-versions.sh` (issue #1388) — выделенный helper для race-safe push:
  `pull --rebase origin <branch>` перед push, retry-loop, **exit≠0** при невосстановимой ошибке
  (раньше job завершался `success` даже когда push терялся). Используется в
  `L-Build Pi Services.yml` (вход `pi`).
