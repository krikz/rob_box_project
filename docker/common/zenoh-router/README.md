# Роутер zenoh с исправлением возврата ExprId

Решение и причины — `docs/adr/0179-zenoh-router-expr-id-fix-own-image.md`. Карточка — #5242.

## Что это

Образ `<реестр>/krikz/rob_box:zenoh-router-1.10.2-pr2835` (linux/arm64 — роутеры плат и шлюз площадки на Main Pi)
и `<реестр>/krikz/rob_box:zenoh-router-1.10.2-pr2835-amd64` (linux/amd64 — роутер площадки на katana,
`docker/site/compose.site.yaml`, #6219): штатный `eclipse/zenoh:1.10.2`, в котором заменены
`/zenohd`, `/libzenoh_plugin_rest.so` и `/libzenoh_plugin_storage_manager.so`. Файлы собраны из тега zenoh `1.10.2`
с патчем `patches/zenoh-pr2835-reclaim-expr-ids.patch` — это три коммита
[PR #2835](https://github.com/eclipse-zenoh/zenoh/pull/2835) одним файлом.

Без исправления каждый узел ROS, который появился и исчез, оставляет в каждом роутере робота около 200 КиБ.
С исправлением — 4–7 КиБ (стенд ПК, 11.12.2026).

## Сборка

Образ собирает workflow `L: Build Zenoh Router` по запросу. Готовый образ он не пересобирает.

Руками, на машине с `docker buildx`:

```bash
docker buildx build --platform linux/arm64 --load \
  -t localhost:5000/krikz/rob_box:zenoh-router-1.10.2-pr2835 docker/common/zenoh-router
```

Сборка идёт без эмуляции: компилятор работает на архитектуре сборщика и собирает под целевую. На ПК с четырьмя
ядрами она занимает около получаса.

## Как образ попадает на плату

Compose трёх плат называет образ целиком: `${SERVICE_IMAGE_PREFIX:-ghcr.io/krikz/rob_box}:zenoh-router-1.10.2-pr2835`.
Плата берёт его из реестра площадки, как образы сервисов. Тег постоянный: переменной `*_TAG` и строки в
`.image-versions.*` у него нет.

- Деплой с `registry_source=local` до первого ssh ищет этот тег в реестре (`scripts/ci/verify_prod_local_tags.sh`).
  Образа нет — деплой останавливается и называет этот workflow. Платы при этом не тронуты.
- Сборщик релиза (`scripts/build/release.py`) записывает образ в `roles.<роль>.images` под именем сервиса
  `zenoh-router`, по digest из того же реестра.
- Уборка реестра (`docker/build/scripts/cleanup_registry.sh --keep N`) этот тег не удаляет: он не оканчивается на sha сборки.

Реестр пересоздан с нуля — сначала запустите `L: Build Zenoh Router`, потом деплой.

## Песочница HIL

Роутер песочницы в режиме HIL работает на том же zenoh с исправлением, собранном под её архитектуру. Образ
собирается на песочнице из этого же рецепта под именем `rob_box_zenoh_router:1.10.2-pr2835`:

```bash
docker build -t rob_box_zenoh_router:1.10.2-pr2835 docker/common/zenoh-router
```

Реестр площадки песочница не использует, как и для образа сима. Имя задаёт `HIL_ROUTER_IMAGE` в
`scripts/hil/hil.conf`; порядок и проверки `hil.sh on` — `docs/runbooks/hil-turns.md` §8.2.

Зачем: узлы стенда рождаются у роутера песочницы. Если он штатный, каждый такой узел оставляет память в роутерах
и узлах робота, хотя роутеры робота исправлены (ADR-0179 §4, опыт Э6).

## Проверка образа

```bash
docker run --rm --entrypoint /zenohd <образ> --version
```

Ожидайте: `zenohd v1.10.2-modified built with rustc …`. Слово `modified` значит, что исходники отличаются от тега.

Проверка работы — три роутера с конфигом проекта и поток короткоживущих узлов; порядок и числа — в #5242.

## Когда менять и когда убирать

- Другая версия zenoh или другой патч — новое имя образа и новая запись в ADR-0179, а не правка на месте.
  Имя стоит в пяти местах: `Dockerfile` (версия), workflow `L: Build Zenoh Router`, compose трёх плат, этот файл и
  ADR-0179. Расхождение ловит `tests/unit/docker/test_zenoh_router_image.py`.
  Порядок: собрать новый образ, проверить, что он в реестре, и только потом вливать compose с новым именем.
- Вышел релиз zenoh с исправлением #2825 — возврат на штатный образ по ADR-0179 §3, каталог удаляется.
