# Первое испытание робота на ROS 2 Lyrical: порядок, проверки, откат (#6302)

| Поле | Значение |
|---|---|
| Статус | Порядок испытаний. Заходы 1–2 — 20.12.2026, итог — §7.1. Второй набор (libpointmatcher, батарея, сторож вслепую): ступени 11–12 раздела 4.5 и «На полу» — по слову владельца |
| Дата | 2026-12-20 |
| Ведёт | Штурман (`vector`) — порядок, стенд HIL, навигация. Разделы плат написали хозяева (имена в заголовках) |
| Эпик | #6302; сводка по навигации — комментарий от 20.12.2026 03:00 МСК в эпике |

Робот стоит на кирпичах: колёса крутятся, корпус не едет. Испытание — это стенд HIL: мир симулятора на песочнице
кормит робота сканом и одометрией, платы работают настоящие. Процедуры стенда — `docs/runbooks/hil-checks.md`,
`docs/runbooks/hil-turns.md`, `docs/runbooks/hil-building.md`.

## 1. Что уже известно

Измерено в симуляторе на песочнице (19–20.12.2026, RTF 1.0): серия по два прохода Humble и Lyrical (сводка №4 эпика
#6302) и опыты ночи 20.12 (сводка №5).

| мир | Humble, два прохода | Lyrical, два прохода |
|---|---|---|
| polygon (4 прохода 0.9–1.1 м) | 4 из 4 оба раза; 20.2 / 14.7 / 14.4 / 14.5 и 20.0 / 14.6 / 14.3 / 14.4 с | 4 из 4 оба раза; 20.0 / 14.6 / 14.4 / 15.0 и 20.1 / 14.9 / 15.1 / 14.9 с |
| turn90 | 49.5 и 49.1 с, восстановлений 0 | 48.8 и 49.0 с, восстановлений 0 |
| dead_end (3 цели) | 1 из 3 оба раза | 1 из 3 оба раза |
| то же со сторожем сирот и финальным подъездом в стеке, как на роботе | один проход: polygon 4 из 4, turn90 49.5 с, ложных отмен 0 | два прохода: polygon 4 из 4, turn90 49.4 и 49.1 с, ложных отмен 0 |

Чего симулятор не показывает и что покажет только стенд:

- образы под процессоры плат (ARM64) на настоящих платах не запускались;
- нагрузка `controller_server` на Main Pi и пропуски его такта;
- отставание одометрии по лидару на плате (на Humble было 0.07–0.64 с, #5315) и работа узла поправки TF
  (`docker/main/scripts/rtabmap/odom_tf_ahead.py`, #6440) при таком отставании;
- шесть доработок Nav2 из `docker/main/nav2/*.patch` на Lyrical не применяются (образ ставит Nav2 1.5.4 из apt).
  Две беды из шести на 1.5.4 уже воспроизведены без стенда (упор держится 30 с вместо 5; путь NavFn у стены не
  строится), по остальным четырём — вопрос к стенду (раздел 5). Испытание идёт с этим списком известных отличий.

## 2. Условия допуска

Испытание начинается, когда верно всё:

1. Образы трёх плат и консоли собраны **одним набором с одного коммита ветки**, базы — с закреплённой версией
   `rmw_zenoh` (#6446). Версия `rmw_zenoh` у консоли и у плат одна (раздел 8.4 `docs/runbooks/quest-site-probe.md`).
2. Проба всего линка «робот — шлюз — ворота — площадка» на этом наборе — `ПРОБА ЛИНКА: OK`
   (раздел 8.3 того же документа).
3. Серия симулятора на вершине ветки не хуже Humble по числу взятых целей.
4. Скрипты стенда зовут окружение дистрибутива стенда (`HIL_ROS_DISTRO`), самотест `scripts/hil/tests/test_hil.sh` зелёный.
   На песочнице лежит образ сима стенда под Lyrical с коммита выкатки и свой чекаут под него (раздел 3.3): Gazebo
   стенда — четвёртая сторона переключения, с образом Humble робот на Lyrical его скан и одометрию не услышит.
5. Робот на Humble исправен перед началом: откат — возврат к этому состоянию, а не починка на ходу.
6. Слово владельца на подъём стенда на Lyrical. Окна выкаток develop в это время нет.

Проверки набора образов (Боцман). Правый столбец — набор `test-9802613`, собранный 20.12.2026 в 03:01–03:26Z:

| что | как проверяется | набор `test-9802613` |
|---|---|---|
| набор собран одним заходом с одного коммита | «L: Build All Services» с ветки: `msgs` → три платы; базы с pin (`build_base_images=true`) — если `docker/base/**` менялся после прошлой сборки баз. Во всех `docker/*/.image-versions.test` один тег `test-<коммит>` | прогон 50573379546 с `980261311`: 17 образов, тег один; пины в ветке — `d8fe1340a`, `2162e3c02`, `95b2526c3` |
| версия `rmw_zenoh` в наборе одна, библиотека связана | страж набора (#6485), katana: `python3 scripts/ci/check_rmw_zenoh_set.py --docker-tag test --image-tag test-<коммит> --ros-distro lyrical` — в каждом образе версия пакета и `ldd -r` библиотеки, код 0. Когда #6485 придёт в ветку, тот же страж — шаг самой сборки набора. До тех пор скрипт берётся из чекаута develop, а манифест сборки — из ветки: `git show <коммит>:docker/build-manifest.yaml > /tmp/build-manifest.yaml` и `--manifest /tmp/build-manifest.yaml` | `0.10.9-1resolute.20261210.231843` в 16 образах, `ldd -r` чисто (`supercollider` без ROS), 11 с |
| пины набора лежат в реестре | katana, дерево на вершине ветки после сборки: `bash scripts/ci/verify_prod_local_tags.sh test` — код 0 | 15 пинов и постоянный тег роутера zenoh на месте |
| образ и чекаут — одно (`nav2`: дерево и настройки из чекаута, узлы из образа) | сухой прогон: `gh workflow run "L-Deploy and Verify.yml" --ref feature/lyrical -f environment=test -f registry_source=local -f dry_run=true` — шаг «Verify images are built from the checkout sources» зелёный. В сухом прогоне нет ни одного шага с ssh: робот не трогается. Правка `docker/main/nav2/**` после сборки набора = пересборка `nav2` | прогон 50576499717 на `7085850c8`: зелёный, образов с полем `sources` 1 |

Набор привязан к коммиту: правка кода ветки после сборки — новая сборка, новый тег и все четыре проверки заново.
Коммит, который трогает только документы, пересборки не требует (так `7085850c8` поверх `980261311`).

## 3. Переключение (Боцман)

Humble и Lyrical друг друга не слышат: ключ темы несёт хеш типа, сообщения теряются молча. Поэтому три платы и
консоль площадки переключаются **одним шагом** и откатываются одним шагом.

Плата узнаёт дистрибутив из чекаута: `docker/<плата>/.env` (`ROS_DISTRO`) и compose; образы — по пинам
`docker/<плата>/.image-versions.test` ветки, реестр — katana. Переключение — обычная выкатка «L: Deploy and Verify» с
ветки `feature/lyrical`; откат — та же выкатка с точки возврата Humble. Отдельного механизма нет.

**Что выкатка умеет (на 20.12.2026, 04:00Z).** Обычная выкатка переводит платы по очереди — Vision, Sound, Main:
около 40 с граф смешанный. Смену дистрибутива ведут отдельные шаги:

- «Distro switch check» (`scripts/deploy/distro_switch.sh check`, #6470) — до первого изменения на роботе. Сравнивает
  дистрибутив работающих контейнеров каждой платы с дистрибутивом чекаута. Дистрибутив меняется, а `restart_scope`
  не `all`, или плата не ответила — выкатка останавливается, робот не тронут;
- «Distro switch: stop all stacks before the first start» (`distro_switch.sh stop`) — при смене, после Pull на всех
  платах: стеки снимаются Main → Sound → Vision, и только потом платы поднимаются. Плата не сняла стек — отказ на
  ней, следующие не трогаются;
- с #6475 тот же шаг после остановки каждой платы снимает копию её данных
  (`--snapshot switch-<откуда>-to-<куда>-<номер прогона>`, `scripts/deploy/data_snapshot.sh`). Снимок не снят —
  отказ на этой плате.

Что где лежит: #6470 — в ветке с синхронизации №6 (#6473, merge-коммит `39ad7da5f`). #6475 (снимок в шаге остановки,
`image_hold.sh`, `data_snapshot.sh`), #6480 и #6493 (указатель `rollback` в реестре), #6485 (страж набора) влиты в
develop 20.12.2026 и придут в ветку следующей синхронизацией. **Испытание — после неё:** workflow и скрипты берутся из
коммита выкатки, без #6475 в ветке выкатка снимок данных не снимет.

Проверено вживую: `check` — шагом выкатки №106 (прогон 50579108481: три платы «humble / humble — совпадает»,
«Смены дистрибутива нет», остановка стеков пропущена); `image_hold.sh` и `data_snapshot.sh` — на Vision Pi 20.12 в
01:43–01:50Z (удержание, скачивание одного образа, снимок и сверка сумм; плата возвращена в исходное); `take` и
`verify` при работающих стеках — на Main Pi и Sound Pi в 03:50Z (базы SQLite с живым писателем скопированы, суммы
сошлись, снимки убраны); список из нескольких образов через stdin — на katana в 03:46Z. Не исполнялись ни разу:
остановка трёх стеков шагом выкатки, снимок внутри этого шага, `restore`.

### 3.1. Подготовка: робот работает на Humble, ничего не останавливается

Скрипты плат лежат в чекауте платы (`~/rob_box_project/scripts/deploy/`) и зовутся на самой плате; `<плата>` в их
параметрах — `main`, `sound` или `vision`.

| № | что | команда | зачем |
|---|---|---|---|
| 0 | на роботе develop не старше `f60496abd` (выкатка №106 и новее; №106 легла 20.12 в 04:12Z, чекаут `19ef5079f`) | на каждой плате: `ls ~/rob_box_project/scripts/deploy/distro_switch.sh ~/rob_box_project/scripts/deploy/image_hold.sh ~/rob_box_project/scripts/deploy/data_snapshot.sh` — все три на месте | откат идёт workflow из коммита точки возврата. Без #6470 и #6475 в нём возврат переведёт платы по очереди, без остановки трёх стеков и без снимка; скриптов для строк 3–5 на плате тоже не будет |
| 1 | точка возврата в git | `git push origin <коммит плат>:refs/heads/rollback/humble-<дата>`; коммит плат — `git -C ~/rob_box_project rev-parse HEAD` на Main Pi (на трёх платах он один) | выкатке нужна ветка, а не sha; develop к откату уйдёт вперёд, а вернуться надо в то же состояние |
| 2 | точка возврата в реестре | katana, чекаут develop: `python3 scripts/build/release.py pointers --registry http://localhost:5000` — имя релиза под `dev` сразу после сборки, с которой робот выкачен; затем `python3 scripts/build/release.py point --release <релиз> --as rollback --registry http://localhost:5000` (#6480). Cron katana не трогается: `rollback` стоит в умолчании `RELEASE_CHANNELS` уборки тегов и сторожа сборки мусора (#6493) | ночная уборка реестра держит по 5 сборок на службу; без указателя образы Humble уйдут, и откат упадёт на шаге Pull. Указатель переставляется после каждой выкатки develop до испытания: 20.12 с 04:14Z он стоит на `dev-1712ad1-1552` (выкатка №106) |
| 3 | образы Humble не уберёт уборка плат | на каждой плате: `bash ~/rob_box_project/scripts/deploy/image_hold.sh running rollback-humble <плата>` → «контейнеров N, образов удержано M», код 0. Сверка: `bash ~/rob_box_project/scripts/deploy/image_hold.sh list` — «образов в списке M, на плате M» | после перевода контейнеров Humble нет, и шаг «Cleanup Docker Artifacts» удалит их образы (8–12 ГБ на плату). Скрипт уборки не трогает образы из списков `/opt/rob_box/releases/<имя>/<плата>/.chuangong-images` (#4375). Зуб, твоё «не убирать до конца испытания» — этим и делается |
| 4 | образы Lyrical лежат на платах заранее | список образов платы по digest — из `release.yaml` набора (команды под таблицей); с машины, которой видны и katana, и платы: `ssh <katana> cat /tmp/lyrical-<коммит>/<плата>.images \| ssh ros2@<плата> 'bash ~/rob_box_project/scripts/deploy/image_hold.sh pull lyrical-<коммит> <плата>'` → «названо N, скачано и удержано N», код 0. Образ не скачался с трёх попыток — код 1 и строка с его именем, остальные удержаны: команду можно повторить | иначе выкатка сначала меняет чекаут, потом качает набор на плату, и всё это время контейнеры Humble работают поверх файлов Lyrical. Скачанное заранее без списка удержания унесла бы первая же выкатка develop |
| 5 | снимок данных | снимает сама выкатка в шаге остановки (#6475): на плате `~/robbox-snapshots/switch-humble-to-lyrical-<номер прогона>/<плата>`. Руками — если снимок нужен до дня испытания: `bash ~/rob_box_project/scripts/deploy/data_snapshot.sh take before-lyrical <плата>`, затем `… verify before-lyrical <плата>`. Что войдёт в снимок: `… dirs <плата>` — каталоги чекаута, которые контейнеры платы подключают на запись | Lyrical может переписать файл так, что Humble его не откроет. Первый кандидат — база RTAB-Map. Стек при `take` может работать: базы SQLite копируются средствами SQLite, остальное — tar; у каждого файла записана сумма sha256. `take` существующий снимок не перезаписывает |
| 6 | снимок состояния | с каждой платы: `docker ps --format '{{.Names}} {{.Image}} {{.Status}}'`, `git rev-parse HEAD`, `cat docker/<плата>/.deployed.env` → каталог испытания | с чем сравнивать после отката |

Список образов для строки 4 — на katana. `release.py build` читает файлы из git, поэтому нужно дерево с `.git`
на вершине ветки после сборки набора; `<коммит>` — семь знаков из тега набора (`test-<коммит>`):

```bash
git -C ~/rob_box_project fetch origin feature/lyrical
git -C ~/rob_box_project worktree add --detach /tmp/lyrical-tree FETCH_HEAD
cd /tmp/lyrical-tree
python3 scripts/build/release.py build --release lyrical-<коммит> --channel test \
    --image-tag test-<коммит> --docker-tag test --git <коммит> \
    --resolve-registry http://localhost:5000 --out /tmp/lyrical-<коммит>
for board in main sound vision; do
    python3 -c 'import sys, yaml
role = yaml.safe_load(open(sys.argv[1], encoding="utf-8"))["roles"][sys.argv[2]]
print("\n".join(sorted(set(role["images"].values()) | set(role.get("external_images") or []))))' \
        /tmp/lyrical-<коммит>/release.yaml "$board" > "/tmp/lyrical-<коммит>/$board.images"
done
cd ~ && git -C ~/rob_box_project worktree remove /tmp/lyrical-tree
```

На наборе `test-9802613` (20.12, 03:32Z) это дало Main 11 образов (9 своих и 2 сторонних), Sound 8 (6 и 2), Vision 8
(5 и 3) — по digest и с адресом реестра, как его видит робот. К скачиванию — уникальные сжатые слои своих образов:
Main 5,58 ГБ, Sound 4,49 ГБ, Vision 2,19 ГБ, на три платы 12,26 ГБ. С реестра на плату идёт 3–4 МБ/с (замер на
Vision Pi, один образ 0,45 ГБ за 2,5 мин): **около часа на три платы**, поэтому предзагрузка — накануне или за час до
шага переключения. Пока она идёт, пульт и шлем делят с ней радиоканал робота.

Место на платах есть: свободно Main 82 ГБ, Vision 93 ГБ, Sound 188 ГБ; набор Humble занимает 10 / 8 / 12 ГБ.

Не проверено: предзагрузка всего набора на три платы (скачивался один образ).

### 3.2. Шаг переключения

| № | что | команда |
|---|---|---|
| 1 | допуск к выкатке | мой `predeploy_check`: стенд свободен, сеансов шлема 0, цель навигации не активна, робот на Humble исправен (условие 5 раздела 2) |
| 2 | перевод трёх плат | `gh workflow run "L-Deploy and Verify.yml" --ref feature/lyrical -f environment=test -f registry_source=local -f restart_scope=all -f triggered_by_agent=vector2 -f triggered_by_reason="Lyrical: первое испытание, слово владельца <время>"` |
| 3 | консоль площадки | Шкипер, раздел 4.4. Начинает, когда выкатка дошла до «Wait for Container Initialization» |
| 4 | проверки плат | раздел 4 |

Что выкатка делает по порядку: предпроверки пинов и исходников → «Distro switch check»: humble → lyrical при
`restart_scope=all` — можно → коммит на трёх платах → чекаут, Pull (секунды: образы уже лежат) →
снять стеки Main → Sound → Vision, после остановки каждой платы — снимок её данных → поднять Vision → Sound → Main →
шлюз площадки берёт правила ветки → уборка (образы из списков удержания не трогает) → проверки контейнеров, журналов
и тем.

Хостовые файлы плат (юнит автозапуска, агент обновления) выкатка с ветки не меняет: шаг «Host files follow the
checkout» работает только на develop и main. Перезагрузка платы во время испытания поднимет тот набор, который
поставила последняя выкатка (`docker/<плата>/.deployed.env`).

Если выкатка остановилась на шаге остановки стеков (плата не сняла стек или снимок не снят), часть плат уже без
контейнеров, а новые ещё не подняты. Это повод для отката (раздел 6), а не для повторного запуска переключения:
откат поднимет Humble на всех трёх платах, причину разбираем на работающем роботе.

Время: вся выкатка 6–8 минут (на Humble с `restart_scope=all` — 4 мин 10 с, плюс снимки). Робот без графа ROS —
около трёх минут: полторы на остановку и старт и полторы на снимок данных Sound Pi. Снимок мерил 20.12 в 03:50Z при
работающих стеках: Main — 1 с (4,7 МБ, 2 базы SQLite), Sound — 87 с (2,2 ГБ, 23 базы SQLite), суммы сошлись; Vision —
11 МБ. Первый старт контейнеров Lyrical на плате не мерил никто.

Проверки журналов и тем в самой выкатке писались под Humble: красный итог или карточка «выкатка с замечаниями» на
первом прогоне сами по себе не отказ — решают проверки раздела 4. Приветствие при старте прозвучит; тихий старт —
только по слову владельца.

### 3.3. Песочница стенда (Штурман)

Стенд HIL — это ещё и Gazebo на песочнице: его узлы пишут скан, одометрию и TF под ID робота. Ключ темы на Lyrical
несёт хеш типа, поэтому образ сима стенда и чекаут песочницы переключаются вместе с платами. Прежние (`rob_box_sim:hil`
— Humble, чекаут `/home/ros2/rob_box_hil`) не трогаем: они — откат стенда.

| № | что | команда (песочница) | норма |
|---|---|---|---|
| 1 | чекаут под Lyrical на коммите выкатки | `git -C /home/ros2/rob_box_hil_lyrical fetch origin feature/lyrical && git -C /home/ros2/rob_box_hil_lyrical checkout --detach <коммит выкатки>` | тот же коммит, что `git rev-parse HEAD` на Main Pi после выкатки |
| 2 | образ сима стенда | `cd /home/ros2/rob_box_hil_lyrical && docker build -f docker/sim/Dockerfile -t rob_box_sim:hil-lyrical-<коммит> .` (с кешем — полминуты; правлен `docker/main/nav2/` — около 11 минут) | образ собран |
| 3 | версия `rmw_zenoh` образа — как у плат | `docker run --rm --entrypoint bash rob_box_sim:hil-lyrical-<коммит> -c 'dpkg-query -W ros-lyrical-rmw-zenoh-cpp'` | версия автора та же, что в наборе (0.10.9); другая — стенд не поднимать, пересобрать образ с закреплённой версией |
| 4 | образ живой (не HIL, робота не касается) | `SIM_IMAGE=rob_box_sim:hil-lyrical-<коммит> SIM_DRI_CARD=/dev/dri/card1 docker/sim/run_bench.sh polygon` | 4 цели из 4 |
| 5 | подъём стенда | с машины оператора, чекаут ветки: `HIL_SANDBOX_REPO=/home/ros2/rob_box_hil_lyrical HIL_SIM_IMAGE=rob_box_sim:hil-lyrical-<коммит> scripts/hil/hil.sh on` | проба линка и гейт §5.1 прошли (ступень 3 раздела 4.5) |

Строки 1–4 робота не касаются и делаются заранее. На 20.12.2026, 04:15Z: чекаут `/home/ros2/rob_box_hil_lyrical` на
`a66800012`, образ `rob_box_sim:hil-lyrical-a668000` собран, `rmw_zenoh` 0.10.9, `polygon` — 4 из 4; перед
испытанием чекаут и образ обновить до коммита выкатки.

Проба линка в `hil.sh on` (шаг 2b его шапки) идёт до остановки моторов: с образом не того дистрибутива она не увидит
`/robot_state_publisher` робота, снимет пробный роутер и замок — робот останется как был. Это и признак перепутанного
образа.

Откат стенда: `scripts/hil/hil.sh off` с теми же переменными, дальше — откат плат (раздел 6); стенд Humble после него
поднимается прежней командой без переменных. Образ сима в Dockerfile версию `rmw_zenoh` не закрепляет (платы —
закрепляют, #6446): до правки это сверяет строка 3.

### 3.4. Наборы после перевода: с `develop` (с 21.12.2026, Боцман)

С 21.12 `develop` — Lyrical (#6777). Набор — сборка «L: Build All Services» с `develop` и ветка испытания
`trial/lyrical-<sha7>`; на робота выкатывается только она (замок на Main пускает `trial/lyrical-*` и
`rollback/humble-2026-12-20`). Каждый шаг — запиской на доску; выкатка — после «НАЧИНАЮ».

1. **Сборка:** `gh workflow run L-Build-All-Services.yml --ref develop -f build_base_images=true -f push_to_registry=true
   -f triggered_by_agent=<кто> -f triggered_by_reason="<набор, что везёт>"`. Не в 00:45–01:20Z: в 01:00Z на katana
   уборка реестра и сборка мусора. Сборка сама кладёт в `develop` три коммита `ci: <плата> SHA tags → dev-<sha7>
   [skip ci]` (пины `docker/<плата>/.image-versions.dev`) и публикует релиз `dev-<sha7>-<номер>`.
2. **Ветка:** исходник сборки плюс только эти три коммита — `git checkout --detach <исходник>`,
   `git cherry-pick <vision> <sound> <main>`, `git push origin HEAD:refs/heads/trial/lyrical-<sha7>`. Влитое в
   `develop` после старта сборки в набор не идёт: допуск отказывает, если после сборки менялось что-то, кроме пинов.
3. **Сухой прогон:** `gh workflow run "L: Deploy and Verify" --ref trial/lyrical-<sha7> -f environment=staging
   -f registry_source=local -f restart_scope=changed -f dry_run=true` — предпроверки #5286 и #5110 (все 15 пинов и
   роутер zenoh в реестре). На платы сухой прогон не ходит.
4. **Допуск:** `python scripts/robot_dev/deploy_gate.py pre --lyrical-build <прогон сборки> --frozen <вершина ветки>` —
   сборка с `develop`, ветка = исходник + пины `dev-<sha7>`, push-прогон «G: Run Tests» исходника зелёный, на платах
   нет плохих контейнеров и `/tmp/hil.lock`, живого диалога нет. «Main не ответил» на первом заходе (22.12 — дважды:
   вход принят, команда не уложилась в 60 с) — повторить через 2–3 минуты; разбор идёт.
5. **Предзагрузка и удержание:** образы ролей набора — `release.py build --channel dev --image-tag dev-<sha7>
   --docker-tag dev --resolve-registry http://localhost:5000` (на katana, из чекаута ветки) — качаются на платы до
   выкатки: `bash scripts/deploy/image_hold.sh pull lyrical-<sha7> <плата> < список` (уборка платы их не тронет).
   Из списка Vision строку `ollama/ollama:latest` убрать: служба выключена (профиль `ai`), а образ тянется на плату
   из интернета и весит гигабайты.
   В реестре — теги `hold-lyrical-<sha7>-<служба>` на те же манифесты: ночная уборка такие не удаляет, и откат на этот
   набор потом не упадёт на Pull.
6. **Выкатка:** та же команда, что в п. 3, без `dry_run`. С #6804 шаг «Host files follow the checkout» идёт и на
   `trial/lyrical-*`: хостовые файлы плат (юниты, `masked-units.txt`, запись загрузки) приходят выкаткой.
   Консоль площадки шаг выкатки берёт по отпечатку входов (#6743, #6779).
   Проверки после подъёма ждут плату до 180 с (#7180): строка «… не ответила по ssh» — это связь с роботом
   (все три платы пропадают разом на 1–2 минуты), а не поломка набора: дождаться связи и повторить п. 7.
7. `deploy_gate.py post` → «КОНЧИЛ» на доску и владельцу → 4.1–4.4 хозяев, 4.5 — стенд Штурмана.

Откат — выкатка предыдущей ветки испытания тем же порядком (п. 3–7). Указатель реестра `rollback` смотрит на последний
релиз Humble `dev-1712ad1-1552` (возврат на Humble — `rollback/humble-2026-12-20`), `humble-final` не ставился —
наборы Lyrical держат удержания из п. 5.

## 4. Проверки после переключения

Каждый хозяин платы даёт 5–10 проверок: команда, что считать нормой, что считать отказом. Проверки читают,
ничего не меняют.

### 4.1. Main Pi без навигации (Мотор)

Все команды — на Main Pi, через 2–3 минуты после подъёма (rtabmap грузит карту). `ros_tool.sh` — клиент роутера
платы, следа в узлах не оставляет; на Lyrical работает после #6420. Мотор и лидар проверяются стоя: первая команда
колёсам — в лестнице навигации (4.5).

Одной командой (только чтение, около двух минут; строка на проверку — `[N] что: PASS|WARN|FAIL|INFO — подробности`,
код выхода 1 при `FAIL`): на плате `bash ~/rob_box_project/docker/main/scripts/trial_checks.sh --commit <коммит набора>`,
с ПК — `ssh ros2@10.1.1.20 'bash -s -- --commit <коммит набора>' < docker/main/scripts/trial_checks.sh`. Таблица ниже —
что он проверяет и как то же сделать руками. Сухой прогон на Humble (20.12 09:17Z) нашёл две ловушки ручных команд:
у контейнеров без `dpkg-query` (строка 2) docker пишет ошибку exec в stdout, а `ros2 control list_controllers`
(строка 3) красит вывод и без терминала; `grep active` ловит и `inactive` — смотреть столбец состояния.

| № | что | команда | норма | отказ |
|---|---|---|---|---|
| 1 | состав и образы | `docker ps --filter label=com.docker.compose.project=main --format '{{.Names}}\t{{.Image}}\t{{.Status}}'` | все службы Main на `*-lyrical-test-<коммит>` одного коммита; `Up`, у служб с healthcheck — `(healthy)`. Служба под прежним тегом с тем же ID образа, что у тега набора, — норма: выкатка `restart_scope=changed` оставляет прежний тег неизменившемуся образу (`plan_recreate.py --restore-tags`) | `Restarting`; `unhealthy` дольше 2 мин; образ другого коммита (другой ID) |
| 2 | одна версия `rmw_zenoh` | `for c in $(docker ps --filter label=com.docker.compose.project=main --format '{{.Names}}'); do printf '%s ' $c; docker exec $c dpkg-query -W -f='${Version}\n' ros-lyrical-rmw-zenoh-cpp 2>/dev/null \|\| echo -; done` | у всех ROS-контейнеров `0.10.9-1resolute…` (#6446); у `zenoh-router`, `cadvisor`, `promtail` — `-` | разные версии у двух контейнеров |
| 3 | `ros2-control`: CAN и контроллеры | `docker logs ros2-control 2>&1 \| grep -E 'CAN controller state\|BUS-OFF\|ERROR' \| tail -5`; `docker exec ros2-control tail -5 /tmp/spawner.log`; `docker exec ros2-control /ros_scripts/ros_tool.sh -t 20 ros2 control list_controllers`; `… -t 12 ros2 topic echo --once /vescsystem/hardware_status control_msgs/msg/HardwareStatus` | `ERROR-ACTIVE`; `diff_drive_controller` и `joint_state_broadcaster` — `active`; `battery_state_broadcaster` — `active` (иначе WARN: `/battery_state` «заряд неизвестен», #6302) и напряжение в `/battery_state_broadcaster/battery_state` 28–43 В (10S Li-ion; `… -t 12 ros2 topic echo --once /battery_state_broadcaster/battery_state sensor_msgs/msg/BatteryState --field voltage`; NaN, 0 или вне — WARN, #6682); HardwareStatus — 4 VESC с `health_status: 1` (сторож статусов, #6619; темы нет — WARN) | `BUS-OFF`/`ERROR-PASSIVE`, контроллер колёс не `active`; VESC с `health_status` не 1 — его статусы молчат дольше 0,1 с, драйвер держит все колёса на нуле; `Failed` в спавнере при обоих `active` — записать (спавнер дожал повтором) |
| 4 | колёса и одометрия колёс (робот стоит) | `docker exec ros2-control /ros_scripts/ros_tool.sh -t 15 ros2 topic hz /diff_drive_controller/odom`; `… -t 15 ros2 topic echo --once /joint_states`; `… -t 15 ros2 topic echo --once --filter "any('Controller Manager Activity' in s.name for s in m.status)" /diagnostics`; `… -t 15 ros2 topic hz /controller_manager/statistics/values` | ≈50 Гц (`update_rate` 50); 4 колеса, скорости ≈0; цикл CM за последние 10 с — 50 ± < 5 Гц (`periodicity.recent.*`, #3749); статистика CM при подписчике ≈50 Гц (#6612) | < 40 Гц, нет темы, колесо с ненулевой скоростью на месте; цикл CM дальше 5 Гц от 50 или сигма > 5 Гц, статистика CM нет или < 40 Гц, промежуток `/diff_drive_controller/odom` > 0,5 с (`max:` у `ros2 topic hz`; порог стопа сторожа «вслепую», #6614) — WARN |
| 5 | предел команды колёс ±28 рад/с (#6390) | `docker exec robot-state-publisher grep -c '<param name="max">28' /tmp/rob_box.urdf` | `4` | `0` — URDF собран без #6390: колёса режутся на ±10 рад/с ≈ 1,14 м/с |
| 6 | лидар | `docker logs lslidar 2>&1 \| grep -E 'Lidar is N10\|open_port\|Successfully initialize\|не найден'`; `docker exec lslidar /ros_scripts/ros_tool.sh -t 15 ros2 topic hz /scan` | `open_port … OK`, `Successfully initialize driver`; частота как на Humble (снять там же до переключения) | `open_port … ERROR`, «адаптер … не найден», нет `/scan`; промежуток `/scan` > 0,5 с (`max:` у `ros2 topic hz`; порог стопа сторожа «вслепую», #6614) — WARN |
| 7 | описание робота и TF лидара | `docker logs robot-state-publisher 2>&1 \| grep -E 'URDF generated\|ERROR'`; `docker exec robot-state-publisher /ros_scripts/ros_tool.sh -t 15 ros2 run tf2_ros tf2_echo base_footprint lslidar_n10` | `URDF generated successfully (N lines)`; лидар в (−0,171; 0; 0,562) — до правки #6983 высота была 0,591 | ошибка `xacro`; `tf2_echo` не находит кадр |
| 8 | **звено `icp_odom → odom` и отставание одометрии** (#6440, #6463) | `docker exec rtabmap /ros_scripts/ros_tool.sh -t 25 python3 /scripts/odom_tf_ahead.py probe --seconds 15` | JSON с `"ok": true`: `link_rate_hz` ≈ 20, `link_lead` медиана ≈ +100 мс, `link_samples_behind_now` 0, `odometry_rate_hz` ≈ частоте скана. **`odometry_lag` (медиана, p95, max) и `odometry_lag_share` (доля старше 0,3 и 1 с) — записать в отчёт**: это первый замер отставания на плате под Lyrical (на Humble 0,07–0,64 с, #5315; сухой прогон 20.12 09:17Z — медиана 138, p95 154, max 179 мс, старше 0,3 с — 0) | `"ok": false`. Если `link_samples_behind_now` > 0 — звено шлёт и `icp_odometry`: `publish_tf_odom:=false` не дошёл. Если `odometry_lag` p95 > 1 с — узел будет молчать (`--stale 1.0`) |
| 9 | `rtabmap`: служба и карта | `docker inspect -f '{{.State.Health.Status}}' rtabmap`; `docker logs rtabmap 2>&1 \| grep -E 'patch_rtabmap_launch\]\|process_guard\]\|odom_tf_ahead\]\|Failed\|ERROR' \| tail -8`; `docker exec rtabmap /ros_scripts/ros_tool.sh -t 20 ros2 topic hz /rtabmap/info` | `healthy`; `Patched …` или `Already fully patched`; «сторож процессов: rtabmap, icp_odometry, odom_tf_ahead»; «шлю icp_odom → odom»; `/rtabmap/info` идёт (≈1 Гц в localization); с набора №4 (#6678) у `icp_odometry` пороги коридора 0.20 / 0.02 (`ros2 param get /rtabmap/icp_odometry Icp/PointToPlaneMinComplexity` и `OdomF2M/ScanInitMinComplexity`), до него — «ядро без правки 0001» | `unhealthy`; «молчу» дольше минуты при живом лидаре; нет `/rtabmap/info`; «Failed to open database» — карта не открылась; ядро с правкой 0001, а пороги не 0.20 / 0.02 — WARN |
| 10 | `teleop`, сторожа, `health-agent`, `perception` | `docker logs proximity-guard 2>&1 \| tail -3`; `docker logs followpath-watchdog 2>&1 \| grep -E '#4458\|#5379'`; `curl -s localhost:9108/containers \| python3 -m json.tool \| head -40`; `for c in teleop proximity-guard followpath-watchdog perception; do printf '%s ' $c; docker logs $c 2>&1 \| grep -cE 'Traceback\|AttributeError'; done` | «зона корпуса …» без повторяющегося «нет свежих скана или одометрии»; оба сторожа подняты; агент перечисляет службы Main `healthy`; `Traceback`/`AttributeError` — 0 | «нет свежих скана или одометрии» дольше минуты; `AttributeError` (`.warn` у rclpy Lyrical); агент не отвечает. «Сторож корпуса не сообщил состояние зоны» — такт не идёт: с набора №28 состояние пишет уже первый такт. До №28 сторож писал только смену состояния, и на №22 скан и одометрия пришли раньше первого такта. Что такт идёт, видно в профиле: `scripts/diagnostics/pyspy_profile.sh main proximity-guard --node proximity_guard_node` — в нём есть `_on_tick` |
| 11 | нагрузка (в отчёт) | доля ядра за окно `--seconds` (Δ utime+stime из `/proc` хоста по PID из `docker top`, одно окно на `nav2`, `rtabmap`, `ros2-control`, `proximity-guard`, `followpath-watchdog`, `lslidar`, `zenoh-router`, `perception`; не `%cpu` из `ps` — он средний за жизнь процесса и после выкатки завышен стартом); `docker stats --no-stream` | в строке — 10 самых занятых, остальное — под ней. №8 в покое (22.12, окно 15 с): `planner_server` 38 %, `icp_odometry` 26,5 %, `proximity_guard_node` 16,3 %, `odom_tf_ahead` 13,7 %, `ros2_control_node` 10,7 %, `rtabmap` 9,6 % — записать для «до/после» | `odom_tf_ahead` > 15 % ядра — сказать Мотору, это не откат |

Подкоманда `probe` для строки 8 в ветке с #6463 (`491863712`). Скрипт приходит на плату чекаутом
(`./scripts/rtabmap:/scripts:ro`), а не образом: пересобирать `rtabmap` ради неё не нужно, нужен чекаут платы не старше
этого коммита. На более старом чекауте — замена:
`docker exec rtabmap /ros_scripts/ros_tool.sh -t 20 ros2 run tf2_ros tf2_monitor icp_odom odom` (частота звена;
отставание одометрии тогда не измерить).

Не проверено до испытания: живые CAN, VESC и лидар N10 на Lyrical; открытие нынешней карты робота rtabmap Lyrical
(версии ядра rtabmap и `rtabmap_ros` те же, что на Humble, но настоящую базу не открывали); выход `icp_odometry` по
SIGINT на плате.

Остановка `lslidar`: драйвер лидара по SIGINT звал `abort()` (так и на Humble; на образе Lyrical замерено: код 134,
дамп памяти), и launch писал `process has died [… exit code -6 …]` на каждой остановке и перезапуске службы. Правка
#6498 влита 20.12 06:02Z: в наборе, собранном после неё, драйвер выходит с кодом 0. В наборе `9802613` и старше
`exit code -6` остаётся — это известно и не откат. Отказ здесь — только если `lslidar` после перезапуска не поднял
`/scan` (строка 6).

### 4.2. Vision Pi (Сокол)

Где: Vision Pi (`ssh ros2@10.1.1.21`). Команды ROS — через `docker exec <контейнер> /ros_scripts/ros_tool.sh …`
(окружение ROS он подключает сам, #6420); у `ros2 topic list/echo` — `--no-daemon`. После подъёма стека ждать
2 минуты (льготный срок сторожа кадров OAK-D). Сцена для проверок 4–8: человек в 1.5–2.5 м перед роботом, метка
AprilTag в поле OAK-D. Составил Сокол (20.12.2026).

Одной командой — все строки таблицы, только чтение, около двух минут: `bash ~/rob_box_project/docker/vision/scripts/trial_checks.sh` на Vision Pi. Строка на проверку: `PASS`/`FAIL` — норма и отказ таблицы, `WARN` — не норма, но и не откат, `INFO` — записать или судить глазами (строки 4–6 и 9: сцена с человеком и меткой). Код выхода 1, если есть `FAIL`.

| # | что | команда | норма | отказ → откат |
|---|---|---|---|---|
| 1 | контейнеры и образы | `docker ps --filter label=com.docker.compose.project=vision --format '{{.Names}} {{.Image}} {{.Status}}'` и `docker inspect -f '{{.Name}} {{.RestartCount}}' oak-d ceiling-camera led-matrix vision-hailo vision-face` | `oak-d`, `ceiling-camera`, `led-matrix`, `vision-hailo`, `vision-face`, `zenoh-router-vision`, `health-agent-vision` — `Up … (healthy)`, образы `*-lyrical-test-<коммит>`, перезапусков 0–1. Служба под прежним тегом с тем же ID образа, что у тега набора, — норма (`restart_scope=changed`, `plan_recreate.py --restore-tags`) | `unhealthy`/`Restarting` или >3 перезапусков за 5 мин у любой из пяти служб зрения |
| 2 | OAK-D: кадры цвета и глубины | `docker exec oak-d /ros_scripts/ros_tool.sh ros2 topic hz /camera/camera/color/image_raw` (10 с), то же для `/camera/camera/depth/image_rect_raw` | ≈5 Гц оба (`i_fps: 5.0`; публикатор ленивый — кадры идут, пока есть подписчик); в `/tmp/oak_driver.log` контейнера — «Driver … connected!», `USB SPEED: HIGH`, `Device type: OAK-D-LITE`, «Driver ready!» (второй заход 20.12: 5,02 / 5,01 Гц) | 0 Гц 30 с подряд; в `docker logs oak-d` — `X_LINK_ERROR`, «No devices detected», «Device discovery failed». Узнаваемые отказы v3 (первый заход 20.12, #6540): «Failed to find device after booting, X_LINK_DEVICE_NOT_FOUND» — нет тома `/run/udev:ro`; «no factory exists for it» (`pipeline_gen::RGBD`) — драйвер запущен исполняемым `driver`, а не компонентом; «No available sensor config … 1280x720» — размер обработки стерео больше 640×480 моно OV7251 |
| 3 | OAK-D: размер и кадр | `… ros2 topic echo --once --no-daemon /camera/camera/color/camera_info` (поля `width`, `height`, `header.frame_id`) | 1280×720, `camera_color_optical_frame` | другой размер или кадр — сломан перенос конфига v3 |
| 4 | OAK-D: IMU | `… ros2 topic hz /camera/camera/imu` | идёт; **записать частоту** — на Lyrical (v3, OAK-D-LITE) 224,8–232,3 Гц, на Humble (v2) 246,8 Гц (20.12; Мотору — для `imu_filter_madgwick`) | 0 Гц |
| 5 | глубина в метрах | человек на рулетке 2,0 м от камеры: `docker exec vision-hailo /ros_scripts/ros_tool.sh -t 40 python3 /scripts/tape_check.py --seconds 20 --truth 2.0` — медиана `distance_m` по `person`/`face` и ошибка против рулетки (то же вручную: `… ros2 topic echo --no-daemon /perception/observations` → `distance_m` при `class_name: person`) | 2,0–2,25 м (на Humble с `low_bandwidth: false` было +0,05…0,19 м), `position_status: ok` | ×2–2,5 (ступенчатая глубина, как при `low_bandwidth: true`) или постоянно `position_valid: false` |
| 6 | AprilTag OAK-D | метка в кадре: `docker exec oak-d /ros_scripts/ros_tool.sh ros2 topic echo --once --no-daemon /detections`; расстояние до центра метки — той же `tape_check.py` (строка `tag36h11:<id>`, из `/tf` детектора); строка `tag36h11:<id> стерео` — глубина стерео в точке метки против `z` её позы, сверка масштаба глубины без рулетки и без человека (`trial_checks.sh` печатает её второй строкой `[6]`, когда метка в кадре) | id метки, поза ≈ рулетке; в строке «стерео» разница в пределах 10 % — `PASS` (робот 21.12, метка 48: −0,5 %); больше — `WARN`: неверна глубина или размер метки (метка 21 была 16 см при `size: 0.119`, +34,7 %, #6715); без метки тишина — норма | метка в кадре, детекций нет 30 с |
| 7 | потолочная камера | `docker exec ceiling-camera /ros_scripts/ros_tool.sh ros2 topic hz /ceiling_camera/image_raw`; `docker logs ceiling-camera 2>&1 \| grep -E 'ERROR\|filesystem_error\|not found after'` | ≈15 Гц; в журнале пусто (кроме «calibration file not found», если калибровки нет); при `CEILING_APRILTAG_ENABLED=true` идёт `/ceiling_tags/seen` | 0 Гц или `/dev/video0 not found` |
| 8 | Hailo-8 | на хосте `hailortcli scan`; `docker logs vision-hailo 2>&1 \| grep 'Vision Hailo node started'` (то же `vision-face`); `… ros2 topic hz /vision/hailo/events` с человеком в кадре | устройство `hailo8`; `mode=real` (не `stub`); события ≈ частоте кадров, пока человек в кадре (пустая сцена — тишина, это норма) | `mode=stub` при `HAILO_ENABLED=true`, «HEF loader failed», ошибка `import hailo_platform` |
| 9 | лица | знакомый человек в кадре: `docker logs vision-face --since 2m 2>&1 \| grep -E 'Узнавание лица\|Встреча'` | «Узнавание лица включено»; узнаёт по имени, как на Humble | падения узла `vision_face` (`process has died`) при живой камере. Без кадра узлы зрения ждут его 120 с (`first_frame_timeout_sec` в `hailo_models.yaml`, #4532; до 20.12 — 10 с и круг перезапусков каждые ~15 с), потом выходят с «не отдал кадр … за 120.0s», и контейнер поднимается сам (#6554); в наборах до #6554 — `unhealthy` при 0 перезапусков, лечение — `docker restart vision-face`, когда `oak-d` уже даёт кадры |
| 10 | LED-лицо | `docker logs led-matrix --since 2m 2>&1 \| grep face.metrics`; глазами — матрица | лицо на матрице; `fps≈25`; сцены сменяются (`wakeup → idle_stare → …`) | матрица тёмная/мусор; нет `/dev/spidev0.0` на хосте; в журнале `Failed to open SPI device` (печатает библиотека pi5neo и идёт дальше — драйвер всё равно пишет «LED matrix initialized»; в наборах до `PYTHONUNBUFFERED=1` в compose (20.12.2026) строка могла появиться только при остановке), `Failed to initialize LED matrix`, `Error displaying`, `Running in simulation mode`; нет `face.metrics` |
| 11 | плата: лишние службы и запись загрузки (#4533) | на хосте `systemctl is-enabled` по списку `host/vision/masked-units.txt` и `robbox-boot-trace.service`; `systemd-analyze` — время последнего старта; `ls /var/log/robbox/boot-trace/` | службы из списка `masked` (их маскирует выкатка, шаг 13 `sync_host_files.sh`), запись загрузки `enabled`; **записать время старта** (21.12 до маски — 8 мин 51 с) | отката нет: `WARN` — `sync_host_files.sh --role vision --apply` (карта перепрошита или маску сняли руками) |

Записать, не критерий отката: нагрузку — доля одного ядра за окно `--seconds`, прирост `usage_usec` в cgroup
контейнеров, печатает `trial_checks.sh` (`oak-d` на Humble — 75–81 %; 20.12: Humble 69,9 %, Lyrical 51,6–66,6 %; 24.12,
набор №14 в покое: `oak-d` 37 %, `led-matrix` 23 %, `vision-face` 20 %, `ceiling-camera` 17 %, `vision-hailo` 16 %).
Снимок `docker stats --no-stream` для сравнения не годится: это одна секунда, у `vision-face` в покое — от 16 до 40 %.
Ещё записать `vcgencmd measure_temp` (ниже 75 °C; 20.12 — 69,2–69,7 °C), частоту IMU (20.12: Lyrical 224,8–232,3 Гц,
Humble 246,8 Гц — Мотору для `imu_filter_madgwick`), поле зрения цветного кадра против того же вида на Humble
(20.12: `camera_info` fx 919,1 против 1007,2 на Humble — v3 с `i_resize_mode: CROP` берёт всю ширину сенсора, v2 в
режиме 1080P брал середину 1920 из 2104 точек; поле зрения шире — 69,7° × 42,8° против 64,9° × 39,3°, предметы в кадре
на 8,7 % мельче: на столько же короче дальность меток AprilTag и порога лица `min_face_px`).

Камера на роботе — **OAK-D-LITE** (моно OV7251, только 640×480), не OAK-D. На Lyrical (depthai 3.13, depthai-ros 3.5.0)
драйвер идёт компонентом `depthai_ros_driver::Driver` в `/camera/camera_container` (healthcheck `oak-d` — по
`component_container`), USB 2.0 (`i_usb_speed: HIGH` — на SUPER камера не загружается), размер обработки стерео
640×480, выровненная к цвету глубина — 1280×720. Разбор первого захода — PR #6540.

**Обрыв USB OAK-D** (эпик #6302: «нужны кадры и восстановление после обрыва USB»; #4532) — не в первое испытание:
после 4.1–4.5 нового набора и не во время замеров ЦП, окно назначает Штурман. На Vision Pi:
`bash ~/rob_box_project/docker/vision/scripts/oak-d/usb_cut_check.sh` — только проверки (порт OAK-D `03e7` ровно один,
кадр не старше 5 с); с `--yes` — программный обрыв: `authorized` 0 → 5 с → 1 у порта камеры из привилегированного
контейнера на образе `oak-d` (питание камеры остаётся — от настоящего выдёргивания отличается этим); `--manual` — кабель
выдёргивает человек, скрипт ждёт и меряет. Пишет время: отключена → вернулась → рестарт `oak-d` → первый кадр,
ошибки журнала драйвера до рестарта и перезапуски `vision-hailo`/`vision-face`. Норма — кадры вернулись без рук
(`PASS`); за 180 с кадров нет — скрипт сам делает `docker restart oak-d` и выходит с 1 (`FAIL`, разбор — в #4532).

Итог 21.12.2026, набор №3, программный обрыв в 08:48:56Z: `PASS` — камера отключена на 2-й секунде, в журнале
драйвера `X_LINK_ERROR` на четырёх потоках, сторож кадров вышел и docker поднял `oak-d` на 3-й (перезапусков 0 → 1),
устройство вернулось на 4-й (`03e7:2485`, после загрузки прошивки `03e7:f63b`), «Driver ready!» и первый кадр — на
12-й; `vision-hailo` и `vision-face` — без перезапусков, кадры подхватили сами. Строка 2 таблицы после обрыва красная
10 минут: она считает строки `X_LINK_ERROR` в журнале `oak-d` и видит сам опыт — это ожидаемо. Выдёргивание кабеля
человеком (`--manual`) — при владельце, #4532.

Холодный старт Vision Pi на Lyrical — 21.12.2026, набор №3, `systemctl reboot` в 08:34:04Z (питание не снималось):
ядро стартовало в 08:34:31Z, дальше от старта ядра — `docker.service` и юнит `robbox-vision` на 47-й секунде (в журнале
`deployed_env: окружение: запись деплоя .deployed.env … — все образы на плате`, строк `No such image` нет), лицо на
матрице на 66-й (`лицо: — -> wakeup`), «Driver ready!» OAK-D на 76-й, `Vision Hailo node started (mode=real …)` у
`vision-hailo` и `vision-face` на 78-й, все 9 контейнеров `healthy` на 84-й — 110 с от команды. `systemd-analyze` —
1 мин 2,6 с; перезапусков 0, `systemctl --failed` пусто; `trial_checks.sh` в 08:37:36Z — `FAIL 0`. Перезагрузки Sound
(08:28Z) и Main (08:41Z) контейнеры Vision пережили без перезапусков, темы Main через роутер вернулись сами. Включение
тумблером после простоя без питания здесь не проверено: 12.12 на Humble docker вставал на 110–288-й секунде из-за
медленного чтения карты памяти (#4533). Температура под полной нагрузкой зрения 21.12 — 71–73 °C при вентиляторе на
ступени 3 из 4 (пороги 50 / 60 / 67,5 / 75 °C), `vcgencmd get_throttled` — `0x0`.

### 4.3. Sound Pi

#### Образы и службы (Зуб)

Всё на Sound Pi (`ros2@10.1.1.22`), только чтение журналов и `docker`. Опорные числа сняты на роботе на Humble
20.12.2026 (выкатка №105) этими же командами. Под ARM64 образы Sound на Lyrical к моменту записи не собирались; на
железе ReSpeaker, динамик, плата датчиков и Lyrical ещё не встречались — пункты 4, 5 и 8 как раз про это.

Одной командой — строки 1–10, 12 и 13 таблицы и маркер пака партитур, только чтение, около 15 секунд: `bash
~/rob_box_project/docker/sound/scripts/trial_checks.sh` на Sound Pi (чекаут платы старше скрипта — с ПК: `ssh
ros2@10.1.1.22 'bash -s' < docker/sound/scripts/trial_checks.sh`). Строка на проверку: `PASS`/`FAIL` — норма и отказ
таблицы, `WARN` — не норма, но и не откат, `INFO` — записать (строка 9 — новая опора; строки 2 и 10 — повторить,
пока младшему контейнеру и сторожу меньше 10 минут). Код выхода 1, если есть `FAIL`. Сухой прогон на Humble
(`--distro humble`) 20.12.2026 09:16Z — 12 с; строка 1 там отказ по делу: `sensor-bridge` на образе прошлой выкатки.

| № | Проверка | Норма | Отказ → откат |
|---|---|---|---|
| 1 | `docker ps --format '{{.Names}} {{.Status}} {{.Image}}' \| sort` | 11 контейнеров; `(healthy)` у десяти не позже 3 мин (у `promtail-sound` проверки здоровья нет). Теги набора у пяти наших образов: `voice-assistant`, `supervisor` (два контейнера: `avatar-supervisor`, `avatar-arbiter`), `telegram-bot` (три: `telegram-bot`, `health-agent-sound`, `health-alert`), `supercollider`, `perception` (`sensor-bridge`). Служба под прежним тегом с тем же ID образа, что у тега набора, — норма (`restart_scope=changed`, `plan_recreate.py --restore-tags`) | `unhealthy` или `Restarting` через 3 мин; у любого из пяти остался образ `-humble-` |
| 2 | `for c in $(docker ps --format '{{.Names}}' \| sort); do echo "$c $(docker inspect -f '{{.RestartCount}} {{.State.OOMKilled}}' $c)"; done` — через 10 мин после старта | у всех `0 false` | счётчик перезапусков растёт или `true`. Следить за тесными пределами памяти: `sensor-bridge` на Humble занимает 94 из 128 МиБ, `health-alert` 15 из 64, `health-agent-sound` 10 из 64 — на Python 3.14 расход не мерил |
| 3 | `for c in voice-assistant avatar-supervisor avatar-arbiter telegram-bot sensor-bridge; do echo "$c: $(docker exec $c bash -c 'echo $ROS_DISTRO $RMW_IMPLEMENTATION; python3 -V; dpkg-query -W -f="\${Version}" ros-$ROS_DISTRO-rmw-zenoh-cpp' \| tr '\n' ' ')"; done` | пять одинаковых строк: `lyrical rmw_zenoh_cpp Python 3.14.x 0.10.9-…` (на Humble сейчас: `humble rmw_zenoh_cpp Python 3.10.12 0.1.11-1jammy…`). Версия `rmw_zenoh` до хвоста сборки — та же, что на Main и Vision | версии расходятся между контейнерами или платами: на Lyrical такие узлы видят друг друга в графе и молча не обмениваются |
| 4 | `docker logs voice-assistant 2>&1 \| grep -E 'ReSpeaker найден\|ReSpeaker LED подключен\|ReSpeaker USB подключен\|Используется аудио устройство\|Sound playback\|TTS playback'` и `… \| grep -c -E 'PortAudioError\|USBError\|NoBackendError'` | шесть строк: `✓ ReSpeaker найден`; `[led_node]: ✓ ReSpeaker LED подключен`; `[sound_node]: ✅ Sound playback: ALSA default device → dmix_respeaker`; `[audio_node]: ✓ ReSpeaker USB подключен для VAD/DoA`; `[audio_node]: ✓ Используется аудио устройство index=0`; `[tts_node]: ✅ TTS playback: … dmix_respeaker`. Счётчик ошибок — 0 | нет любой из шести через 2 мин или счётчик не 0. Это первая встреча PortAudio из исходников и pyusb под 3.14 с настоящей платой |
| 5 | `docker logs supercollider 2>&1 \| grep -E 'JACK running\|sample rate\|SuperCollider 3 server ready\|Connected jack:out_'` | пять строк: `JACK running…`, `SC_AudioDriver: sample rate = 16000`, `SuperCollider 3 server ready.`, `Connected jack:out_1 -> system:playback_1`, `…out_2 -> system:playback_2` | JACK не поднялся, нет `server ready`, порты не соединены — музыка и звуки-ответы молчат |
| 6 | `docker logs avatar-supervisor 2>&1 \| grep 'avatar_supervisor started'`; `docker logs avatar-arbiter 2>&1 \| grep 'avatar_arbiter started'`; у обоих `… \| grep -c 'Traceback (most recent call last)'` | `avatar_supervisor started: mode=active, …`; `avatar_arbiter started: mode=active, …, typed_services=True`; трасс 0 | нет строки старта через 1 мин или есть трасса: через арбитра идут команды движения от голоса и консоли |
| 7 | `docker logs telegram-bot 2>&1 \| grep -E 'TelegramNode: thin ROS 2 bridge\|metrics server listening'`; затем сообщение владельца боту и `… \| grep 'tg-in' \| tail -1` | обе строки старта; строки `audio_common_msgs недоступен — /radio выключен` нет (#6408); `📨 [tg-in] chat_id=… text=…` не позже 5 с после сообщения | нет `[tg-in]`: робот не слышит чат, и агенты теряют связь с владельцем — их сообщения ходят через этот же контейнер; рация `/radio` выключена — в образе нет `audio_common_msgs` |
| 8 | `ls -l /dev/sensor_hub; docker logs sensor-bridge 2>&1 \| grep -E 'perception_bridge up\|Sensor UART\|sensor hub: firmware\|sensor hub reports' \| tail -4` | `/dev/sensor_hub` есть; `perception_bridge up (port=/dev/sensor_hub … stub=False …)`; `sensor hub: firmware 3.1.0, protocol 1, …`; `sensor hub reports real sensors` | `stub=True` или нет строки `firmware`: последовательный порт платы датчиков не открылся. Последней идёт `Sensor UART … is gone` или `is not there yet` — платы нет на USB, мост её ждёт. Журнал копится с создания контейнера: строка `firmware` выше них — от прошлого подключения (21.12.2026 плату сняли, а проверка по старой строке давала PASS) |
| 9 | `docker exec voice-assistant /ros_scripts/ros_tool.sh ros2 topic list \| wc -l` и то же с `node list` | на Humble сейчас 233 темы и 62 узла со всех трёх плат. На Lyrical число будет другим (Nav2 1.5 именует иначе) — записать при первом запуске как новую опору | `ModuleNotFoundError: ros2cli` (ушло бы исправление #6420) или тем меньше сотни: Sound видит только себя |
| 10 | `docker logs -t --tail 1 health-alert` | `container_alert: жив — узлов отвечает 4 из 4, контейнеров 39, красных сейчас 0` (узлы — три Pi и площадка на katana, #6302; число контейнеров на наборе испытания может отличаться — записать). Строку «жив» сторож пишет раз в 10 мин, первую — через секунду после своего старта: это снимок на минуту записи. После холодного старта платы в первой строке красные все, кто ещё поднимался (21.12.2026: в 08:28:59Z четыре красных, следующая строка в 08:39:12Z — `красных сейчас 0`); пока сторожу меньше 10 мин, это `INFO` — повторить после следующей строки | `красных сейчас` не 0 или отвечают не все узлы (`узлов отвечает 3 из 4`) в строке сторожа, которому больше 10 мин. Владельцу сторож пишет сам — когда контейнер красный дольше 5 мин |
| 11 | `head -2 /opt/rob_box/scores/.complete` против sha256 `docker/vision/scripts/resource_pack/score_library.lock.json` чекаута; `df` каталога пака; проба ядра голоса по `score_index.db` пака (`works.readable_title`, #6855) | `INFO`: версия пака по lock, «нечитаемых названий N, авторов M из K». Паки 2026.12.26.2, 2026.12.26.1 и 2026.12.24.1 — 26, 0 из 139549; 2026.12.22.1 — 17, 0 из 138627 (замеры индексов на katana) | не отказ: маркер ≠ lock — `WARN` (запись soft, сет по теме идёт на RTTTL); «имена не проверены» — ядро старше 0.7.201 или индекса нет |
| 12 | `docker exec voice-assistant /ros_scripts/ros_tool.sh python3 -c …` (одна проба: откуда `audio_common_msgs`, есть ли `pixel_ring`, версия `rob-box-dialog-core`) — для наборов после испытания | `audio_common_msgs` из `/opt/ros/lyrical` (#6408), `pixel_ring` нет (#6407), ядро = пин `docker/sound/voice_assistant/Dockerfile` чекаута. На наборе испытания `test-f067df2` — `WARN`: пакет из `/ws/install`, `pixel_ring` есть (прогон 20.12 18:22:28Z) | `audio_common_msgs` не найден или проба не ответила — `FAIL`; ядро не по пину — `WARN`, сверить набор |
| 13 | `docker logs voice-assistant 2>&1 \| grep -o ' voice_model=[^ ]*' \| tail -1` — для наборов с #3999 | имя модели голоса из профиля, который называет `voice_model_profile` в `docker/sound/config/voice_assistant/speaker_id_node.yaml` чекаута; параметр пуст — `resemblyzer` | `FAIL`: работает другая. Узел не падает, а переходит на `resemblyzer` и пишет причину строкой `❌ [issue #3999] модель голоса … не включилась`; кто представился новой модели, тот ему незнаком. Чаще всего нет файла весов в `/opt/rob_box/models` — `docs/dialog/voice_models_2026-12-24.md` |

Не отказ (есть и на Humble): в `supercollider` — `FAILURE IN SERVER /n_free Node … not found`, `Zeroconf: failed to create client`, `Buffer UGen: no buffer data`; в `telegram-bot` — `WARN Telegram is unreachable (…)` (обрыв связи с Telegram, бот повторяет сам; в наборах до №21 включительно — `Exception happened while polling for updates` с трассой `httpx`), `audio_common_msgs недоступен — /radio выключен`; в `sensor-bridge` — `sensor hub errors: adc_reference` (перемычка на плате, не ПО); в `voice-assistant` — `HPFONOFF: не записан — запись параметров ReSpeaker выключена (#6403)` (на образах до #6403 — `HPFONOFF: write_parameter вернул False`).

Холодный старт Sound Pi на Lyrical — 21.12.2026, набор №3, `sudo reboot` в 08:28:12Z: плата загрузилась в 08:28:36Z,
юнит `robbox-sound` отработал с 08:28:52Z по 08:29:04Z (`ActiveState=active`, `Result=success`, в журнале `deployed_env:
окружение: запись деплоя .deployed.env … — все образы на плате`, строк `No such image` нет), те же 11 контейнеров на тех
же образах `healthy` к 08:29:49Z (опрос раз в 10 с), приветствие `Загрузка завершена, все узлы на месте. Готов к
работе!` в 08:29:49Z; `trial_checks.sh` в 08:39:27Z — `FAIL 0`. Не отказ после загрузки платы: `docker stats` у
`sensor-bridge` показывает 153 из 192 МиБ вместо 117 до перезагрузки. 82 МиБ из них — файловый кэш: из контейнеров с ROS
этот после загрузки стартует первым (08:28:51Z, остальных в 08:28:57Z создаёт юнит), и прочитанные им файлы записаны на
его cgroup (`memory.stat` в 08:40Z: `anon` 91 МиБ, `file` 82 МиБ; `memory.events`: `max 0`, `oom_kill 0`). К 09:05Z
контейнер восемь раз дошёл до предела (`max 8`): `anon` вырос до 98 МиБ (до перезагрузки было 112), и ядро вытеснило 959
страниц кэша (3,7 МиБ). Обратно их никто не запросил (`workingset_refault_file 0`), `oom_kill 0`, контейнер `healthy`,
перезапусков 0 — кэш уступает место, как и должен. Отказ — `oom_kill` больше 0 или растущий `workingset_refault_file`:
значит, вытеснять уже нечего.

Для отката: на Sound Pi лежат образы `*-humble-dev-<коммит>` последней выкатки — до конца испытания их не убирать,
откат Sound — это `compose up` на них без скачивания.

#### Ход диалога (Баюн)

Всё на Sound Pi, контейнер `voice-assistant`. Опорные числа: робот на Humble 20.12.2026 — `healthy`, 46 % одного ядра,
1.77 ГиБ из 5, смертей узлов 0; проба хода на ПК на образе Lyrical — 10 узлов, трасс 0, пять реплик из пяти `finished`.

Одной командой — `docker/sound/scripts/trial_dialog_checks.sh`, только чтение `docker inspect/logs/stats`; текст людей,
ответов робота и аргументы тулов не печатает. Чекаут набора его не содержит — копия идёт с ПК:
`ssh ros2@10.1.1.22 'bash -s' < docker/sound/scripts/trial_dialog_checks.sh` — строки 1–4 и 8 по журналу с последнего
старта контейнера; после условленного действия (п. 5, 6, 9 или `inject.sh`) — с `'bash -s -- --since 2m'`, тогда ещё
5–7 и 9 по этому окну. Строка на проверку `PASS/WARN/FAIL/INFO`, код выхода 1 при `FAIL`.

| № | Проверка (команда — только чтение) | Норма | Отказ → откат |
|---|---|---|---|
| 1 | `docker inspect -f '{{.State.Health.Status}}' voice-assistant` | `healthy` не позже 2 мин от старта (проверка здоровья смотрит и возраст отметки захвата звука) | `unhealthy` через 2 мин |
| 2 | `docker logs --since "$(docker inspect -f '{{.State.StartedAt}}' voice-assistant)" voice-assistant 2>&1 \| grep -c "process started with pid"` и `… grep -c -E "process has died\|has finished cleanly"` — с последнего старта: после `docker restart` журнал хранит и прошлый запуск с его остановкой | 10 стартов, 0 смертей | узел падает и поднимается по кругу. Смерти на остановке (`pa_jack.c:820: Terminate: Assertion` и код −6, Humble 19.12 14:39Z) — не отказ |
| 3 | то же окно: `… grep -c "Traceback (most recent call last)"` | 0 | любая трасса из `rob_box_voice` / `rob_box_mcp_tools` / ядра |
| 4 | строки старта в журнале: `▶ Захват аудио запущен`, `✅ dialog_node v2: personality`, `🎙️ speaker_id_node ready`, `TTS provider_state → 'minimax' (… reason: startup)`, `🔐 /mcp/execute: аутентификация включена` | все пять есть | нет любой из них через 2 мин; строка `[assembly] … provider … unavailable` (ключи не дошли до контейнера) |
| 5 | человек в 1–2 м говорит «Роббокс, привет»; `docker logs --since 1m voice-assistant \| grep -E "🎤 STT|\[turn\]|SpeechEvent"` | за 10 с: `🎤 STT: …` → `📊 [turn] … stage=done status=finished … llm_provider=deepseek` → `SpeechEvent started` → `SpeechEvent finished … spoken_chars` = `text_len`; ответ слышен из динамика | нет `🎤 STT` (робот не слышит); `status` не `finished`; `SpeechEvent rejected`; `synthesized` есть, а `started` нет дольше 5 с |
| 6 | «Роббокс, который час в Токио?» (на просто «который час?» отвечает код, `llm_calls=0`) | в журнале `📥 Запрос выполнения: get_current_time` → `✅ Инструмент get_current_time выполнен успешно`, затем `📊 [turn] … llm_calls=2`; робот называет время. Стадия `executing` — только в теме `/dialog/turn_event`, в журнал она не пишется | запрос без исхода, `🚫 Отклонён неаутентифицированный /mcp/execute` или `❌ Инструмент … завершился с ошибкой`: связь `dialog_node` ↔ `mcp_server` (`/mcp/execute` → `/mcp/result`) не работает |
| 7 | после п. 5: `… grep "SpeechEvent synthesized"` | `provider=minimax` у первой `synthesized` реплики (`provider=prefetch` — повтор уже синтезированного звука) | `💀 minimax помечен мёртвым` с причиной `TypeError` / `ImportError` (код, а не сеть). Сетевая причина — не отказ, а пометка: робот говорит через Yandex или Silero |
| 8 | `docker stats --no-stream voice-assistant` через 5 мин покоя | память до 2,5 ГиБ, ЦП до 80 % одного ядра | память выше 4 ГиБ или в журнале `exit code -9` |
| 9 | сообщение боту в Telegram (контейнер `telegram-bot`) | ответ за 15 с; в журнале `voice-assistant`: `💬 [tg-agent] … stage=done status=finished` | ответа нет |

Без человека у робота пункты 5–6 заменяет `scripts/robot_dev/inject.sh "Роббокс, привет"` — робот ответит вслух; так
проверяется всё, кроме микрофона и распознавания.

Не отказ: `⚠ Renardo samples missing` и строки `Music stack …`, пока не поднялся `supercollider`; ошибки
`opentelemetry … exporting traces`, если машина мониторинга недоступна.

#6451 и #6454 в ветке с синхронизации №5 (#6464, merge-коммит `3b40e5ee0`): без них при быстром отказе обеих облачных
озвучек очередь речи запирается и робот молчит до перезапуска узла (#6450). Образ `voice-assistant` набора (и `supervisor`
поверх него) должен быть собран с коммита не раньше этой синхронизации; образы с `8004d93f` этих правок не несут.

### 4.4. Консоль площадки и шлюз (Шкипер)

Где: машина площадки katana (`ssh ros2@10.1.1.249`), шлюз — на Main Pi. Команды ROS в консоли — через
`docker exec rob-box-quest-site /ros_scripts/ros_tool.sh -t 9 …`. Числа нормы в строке 6 сняты 20.12.2026 на боевой
консоли Humble этими же командами: `/scan` 10.0 Гц, цветная камера 5.0 Гц, потолочная 4.8 Гц.

**Образ и переключение — сами: переключение с набора №4, образ с набора №6 (21.12.2026).** Пуш в `develop`, который меняет входы образа консоли, собирает
`quest-lyrical-dev-<коммит>-amd64` («L: Build Site Image», #6779). Выкатка ставит консоль шагом «[katana] Site console
follows the checkout» (#6692) сразу после шлюза: считает отпечаток входов консоли по чекауту набора и берёт образ с тем
же отпечатком — образа коммита ветки испытания нет, годится образ исходника сборки из демона katana (#6743; ветка
испытания — исходник плюс пины, входы консоли у них те же). При сеансе шлема — «консоль ждёт» (`::notice`), заменит
следующая выкатка. Консоль недоступна ~15 с. Порядок шага и его ответы — раздел 9 `docs/runbooks/quest-site-probe.md`.
Правила шлюза приезжают выкаткой Main, отдельного шага нет.

Перед выкаткой (условие допуска раздела 2) — только убедиться, что образ того же отпечатка есть, если шаг скажет
«консоль отстала»: собрать `python3 scripts/ci/build_site_image.py --tag dev-<коммит>` на katana (2–3 мин по кешу, база
по хешу входов не пересобирается) или перезапустить упавший запуск «L: Build Site Image». Проба всего линка (раздел 8.3
`docs/runbooks/quest-site-probe.md`, 22 с) — когда меняются правила шлюза, ворота или дистрибутив, а не на каждый набор.

Проверки после переключения (только чтение; ждать минуту после `healthy` консоли):

Строки 1–6 гоняет сама выкатка — шаг «[katana] Site console checks (§4.4)» «L: Deploy and Verify»: итог — в журнале
шага и в Summary, FAIL строки — предупреждения, выкатку шаг не красит. Повторить или добавить строку 7 — одной командой
с ПК (ssh на машину площадки и на Main Pi), итог `PASS`/`WARN`/`FAIL` по строкам и код выхода; строку 7 (`--tables`)
скрипт сам не запускает, пока контейнеры Main Pi и площадки моложе 10 минут. Строки 8–9 — руками.

```bash
python scripts/quest/site_trial_checks.py --site-ssh ros2@10.1.1.249 --gateway-ssh ros2@<Main Pi> --tables
```

| # | что | команда | норма | отказ → откат |
|---|---|---|---|---|
| 1 | консоль: образ и здоровье | `docker inspect rob-box-quest-site --format '{{.Config.Image}} {{.State.Health.Status}} {{.RestartCount}}'` | `…quest-lyrical-dev-<коммит>-amd64` — коммит набора или другой с тем же отпечатком (журнал шага выкатки: «тот же отпечаток входов»), `healthy` не позже 60 с, перезапусков 0 | не `healthy` через 2 мин или счётчик перезапусков растёт |
| 2 | версия `rmw_zenoh` одна | katana: `docker exec rob-box-quest-site bash -c 'dpkg-query -W "ros-${ROS_DISTRO}-rmw-zenoh-cpp"'`; Main Pi: то же в `lslidar` | версия автора одна (0.10.9), хвост синхронизации может отличаться | разные версии автора (0.10.9 против 0.10.10) — набор собран не разом |
| 3 | шлюз на Main Pi взял правила ветки | `docker exec zenoh-site-gateway grep -c '_buf_cpu' /tmp/zenoh_site_gateway.json5`; `docker inspect zenoh-site-gateway --format '{{.State.Health.Status}}'`; `curl -s http://127.0.0.1:8001/@/local/router \| grep -o -E '"whatami": ?"router"' \| wc -l` | 12 строк (не 0); `healthy`; соседей-роутеров 2 | 0 строк и пересоздание (`up -d --force-recreate`, раздел 3.4) не помогло; сосед один дольше 2 мин |
| 4 | консоль слышит робота, руль виден, версии сообщений совпали | `curl -s http://127.0.0.1:8766/healthz` | `robot.age_ms` 0…500; `supervisor_service: ok`; `type_mismatch: []` (поле есть в образе консоли с коммита не раньше синхронизации №5, #6464; нет поля — образ старше, смотреть журнал, строка 5) | `age_ms: -1` при поднятом Main; `missing` дольше минуты после лечения по 3.8; непустой `type_mismatch` — консоль и платы собраны с разных определений сообщений |
| 5 | журнал консоли чист | `docker logs rob-box-quest-site 2>&1 \| grep -v PIN \| grep -c -E 'Traceback\|разные версии сообщений'` | 0 | трасса из `rob_box_quest`; строка «разные версии сообщений» |
| 6 | данные идут через шлюз — и те, что на Lyrical шли бы по второму ключу | три раза `docker exec rob-box-quest-site /ros_scripts/ros_tool.sh -t 9 ros2 topic hz <тема>` для `/scan`, `/camera/camera/color/image_raw/compressed`, `/ceiling_camera/image_raw/compressed` | ≈10 Гц; ≈5 Гц; ≈5 Гц (издатель 15, шлюз прореживает) | `/scan` идёт, а камер нет 30 с — шлюз на старых правилах (строка 3); после пересоздания шлюза всё ещё нет — откат. Потолочная 15 Гц — не откат: записать, правило прореживания не сработало |
| 7 | службы и подписки робота дошли до площадки | с ПК: `python3 scripts/quest/site_tables_check.py --gateway-ssh ros2@<Main Pi> --site-ssh ros2@10.1.1.249` — **только когда перезапуски кончились** (опрос таблиц во время объявлений вешает роутер, раздел 3.8) | код 0, «нет у площадки 0» | после лечения по 3.8 (перезапуск ворот, повтор сверки) у площадки по-прежнему нет служб |
| 8 | мостик рисуется | вход на `https://quest.rob_box.local/` с ПК или эмулятора шлема, PIN | «РОБОТ: НА СВЯЗИ», кадр цветной камеры, плитка `РУЛЬ` — «СВОБОДЕН»; мой пульт (`console_programs_check`) — 26 программ ×4, ошибок страницы 0 | страница не открывается, мостик пуст, `РУЛЬ` — «НЕТ СЛУЖБЫ» при `supervisor_service: ok` |
| 9 | руль с мостика (робот на кирпичах; по слову владельца, после проверок плат) | взять руль на мостике, тронуть стик, «СТОП», отпустить руль | `РУЛЬ` — «МОЙ»; колёса на кирпичах отзываются; «СТОП» останавливает; после отпускания — «СВОБОДЕН» | заявка на руль без ответа; «СТОП» не останавливает — **немедленный откат** |

**После руля на кирпичах — `docker restart rtabmap` на Main Pi до любых целей Nav2.** Колёса крутятся, лидар стоит:
`icp_odometry` с подсказкой колёс (`odom_guess_frame_id:=odom`) набирает ложный путь, и ICP по такой локальной карте
дорожает. 20.12.2026 после проверки руля: `distance_travelled` 20,8 м у стоящего робота, 0,26 с на скан при скане раз
в 0,1 с, `/odom` 4 Гц вместо 10, лаг p95 0,46 с, rtabmap отвергал локализацию («graph error ratio 13»).

Цель с карты мостика (принята → едет → доехал, отмена) проверяется в лестнице навигации (4.5): до неё консоль проверена
пробой линка на «роботе»-заглушке, на настоящем Nav2 1.5.4 — впервые на стенде. Если Nav2 от цели отказался, мостик
называет причину из итога цели Nav2 1.5 — «СДАЛСЯ: нет пути», «застрял», «цель в препятствии», «нет TF» (#6472), а слова
самого Nav2 лежат в журнале консоли: `docker logs rob-box-quest-site 2>&1 | grep 'Nav2 сдался'`. Просто «СДАЛСЯ» без
причины — Nav2 кода ошибки не поставил; тогда причину искать в журнале `nav2` на Main Pi.

Откат консоли — выкаткой ветки отката: шаг поставит образ её отпечатка (образы прежних наборов удержаны в демоне katana:
на 21.12.2026 — `dev-b72bf91` для №5, `dev-3e1d085` для №4). Возврат на Humble (`rollback/humble-2026-12-20`) — раздел
8.5 `docs/runbooks/quest-site-probe.md`, образ `quest-humble-dev-7ebdae9-amd64` (репетиция 21.12.2026 — 19/19). Шлюз при
откате не трогаем. Проверка отката — строки 1, 4, 6 таблицы.

Записать, не критерий отката: время от `up` до `healthy`; `docker stats --no-stream rob-box-quest-site`; `robot.age_ms` в покое.

### 4.5. Навигация (Штурман)

Проверки идут лестницей: следующая ступень — только после зелёной предыдущей.

Ступени 4–7 — одной командой на поднятом стенде: `scripts/hil/ladder/run_nav_steps.sh --out <каталог>`. Проверит замок и
изоляцию, пошлёт две цели подряд (мир `polygon`: за проёмами 0,90 и 0,95 м; для другого мира — `HIL_NAV_STEPS_GOALS`),
снимет процессы Nav2 до и после, заберёт журналы и выдаст вердикт (`nav_steps_verdict.py`, выход 0/1/2); ступени 2 и 10
— по тем же журналам.

Разговор в пути — `scripts/hil/talk/run_talk.sh --out <каталог>` на этаже с картой «этаж полный», зрением и глубиной
(`docs/runbooks/hil-vision.md` §2): прочесть табличку и подъехать к ней, маршрут с вопросами, «не надо туда ехать»,
«поезжай лучше сразу в холл», «стоп». Судит по журналу голоса и настоящей позе модели в Gazebo. Модель отвечает
по-разному, поэтому спорную сцену гоняй с `--repeat 3`. Быстрая проверка тех же слов без робота —
`scripts/dialog/dry_ride.py`.

| № | Что | Норма | Отказ |
|---|---|---|---|
| 1 | Узлы Nav2 активны, healthcheck контейнера `nav2` зелёный | все узлы `active` | узел не активировался |
| 2 | В журнале `nav2` за минуту простоя нет `Transform timeout`, `Extrapolation Error`, `Segmentation fault` | 0 строк | любая из строк |
| 3 | Гейт подъёма стенда (`scripts/hil/hil.sh`, §5.1 в его шапке): у темы команд контроллера и у выхода `twist_mux` ровно по одному подписчику | стенд поднялся | сим погашен гейтом |
| 4 | Одна цель по прямой на стенде | взята | не взята за срок |
| 5 | **Вторая** цель подряд (на ней `bt_navigator` падал до #6431) | взята, `bt_navigator` жив | падение узла |
| 6 | Пропуски такта: строки `Control loop missed its desired rate` в журнале `nav2` за ступени 4–5 | не больше 5 % тактов: на стендах наборов №2, №3, №6–№8 — 11–29 строк за две цели, это 1,6–4,1 % (в симуляторе 0–2 на мир) | каждый такт |
| 7 | Доля ядра у `controller_server` за ступени 4–5 | сравнить с Humble (16.12.2026: 31 % ядра, 0.3 % пропусков на маршруте этажа); на стендах наборов №2, №3, №6–№8 — 22,8–29,6 % | заметно выше — записать число, решает владелец |
| 8 | Поворот за угол (`docs/runbooks/hil-turns.md`) | взят без восстановлений или с теми же, что на Humble | хуже Humble |
| 9 | Отмена цели оператором | робот встал, строки `Failed to get result … in node halt` нет | команда скорости продолжает идти |
| 10 | Сторож сирот и финальный подъезд за ступени 4–9: `docker logs followpath-watchdog 2>&1 \| grep -E '#4458 сирота\|#4694\|#5379'` | строк «#4458 сирота FollowPath» нет; у цели с доворотом — «#4694 … финальный подъезд снят»; «#5379 локализация жива» (в симуляторе на 1.5.4 — 18 прогонов, ложных отмен 0) | «сирота» на обычной цели: сторож оборвал поездку — записать `goal_id` и время, следующие ступени после разбора |
| 11 | Тупик `dead_end` стенда (набор №3: голый контур поведениям #6622; честного отказа разворота у торца — #6629 — в наборе ещё нет): `turn_out`, `back_in`, по 3 прогона; в журнале `nav2` строка «Поведениям — контур корпуса без footprint_padding», `ros2 param get /behavior_server local_footprint_topic` → `behavior_footprint`; счёт отъездов по журналу `nav2` — «Collision Ahead» сразу (в такт старта) и после хода (Кузнец, итог в #6622) | касаний 0; отъезды поведений двигаются: `backup`/`drive_on_heading` «completed», «Collision Ahead» сразу — единицы. **Сведения, не отказ:** стопы сторожа на развороте у цели и TIMEOUT цели — до #6629 (сим со сторожем 20.12: `turn_out` TIMEOUT в 6,5 см от цели, 13 стопов на развороте, касаний 0); записать позу и угол | касание стены по правде Gazebo; отъезды снова все «Collision Ahead» сразу, как до #6622 (сим 20.12: 52 из 56) — решает владелец, выключатель `NAV2_BEHAVIOR_BARE_FOOTPRINT=false` в `.env`, без пересборки |
| 12 | Сторож вслепую (#6614, второй набор): езда вперёд (`FollowPath` или пульт `/cmd_vel_web`) → подача скана останавливается → команда прямо назад → скан вернулся. Одной командой на поднятом стенде: `scripts/hil/blind/run_blind_step.sh --out <каталог>` — проверит изоляцию, проедет сценарий пультом, вернёт скан при любом сбое и выдаст вердикт по пробнику и журналу сторожа (`blind_verdict.py`, выход 0/1/2). Вручную — так: Скан снимает сервис частоты датчика Gazebo, мост с часами и одометрия колёс идут: на песочнице `docker exec rob-box-hil-gazebo bash -c 'source /opt/ros/lyrical/setup.bash; gz service -s /scan/set_rate --reqtype gz.msgs.Double --reptype gz.msgs.Empty --timeout 2000 --req "data: 0.05"'` (кадр раз в 20 с); вернуть — то же с `data: 10` (ноль и больше 10 сервис отвергает; кадры пойдут, когда выйдет уже назначенный срок, — до 20 с) | «… — зона НЕ контролируется» в журнале `proximity-guard` через ~0,5 с после последнего кадра и `→ stop (до корпуса —)`, нули в `cmd_vel_emergency` 20 Гц (такт сторожа), колёса стоят; прямо назад (`angular.z` 0) — едет; после возврата скана — «скан и одометрия идут — зона под контролем», дальше обычная оценка зоны. Набор №3, 21.12: стоп через 0,51 с после последнего кадра, назад −0,10 м/с, ненулевых в `cmd_vel_emergency` 0 (#6456) | колёса крутятся вперёд вслепую; ложный стоп при живом скане — записать время (Сокол, итог в #6456) |

#### На полу при владельце (второй набор, после ступеней 1–12)

Робот снимается с кирпичей только при владельце. Весь первый день — провод, батарейки часов, колёса, пол, что делает
владелец и кто ведёт — по порядку в #5396; здесь только пол.

До пола, пока робот на кирпичах:

- **Провод зарядки** (Мотор). 21.12 робот без зарядки прожил 33 мин, а через час с небольшим — 2 мин 40 с. Поэтому
  сначала опыт: владелец снимает провод, робот стоит включённый до отсечки или до часа. Счёт —
  `scripts/diagnostics/vesc_battery_log.py`: `record` на Main раз в секунду пишет напряжение всех VESC и сбрасывает
  его на диск, `report <журнал>` называет, когда сняли провод, сколько робот прожил и как падало напряжение. Грубо то
  же видно в Loki: строка `батарея … В` журнала `perception` раз в минуту. Потом снова зарядка, пока шина не вернётся к
  ~41 В, и на полу без провода — не дольше половины измеренного времени. Меньше 30 мин — батарею менять, а пол весь на
  проводе: развороты туда и обратно (`rotation_axis.py` с `--turns 0.5`), прямая — на длину провода.
- **Колёса** (Мотор, #6750): тугое ЛЗ (VESC 81), дребезг холла ЛП (49) и ПЗ (124). Осмотр при снятом питании и пробы
  после него — чек-лист в #6750. Моторы местами не менять: провалы скорости на 0,05 м/с — ошибка оценки в прошивке
  VESC, vesc_nexus 2.5.0 им не верит.

**Сначала убрать с пути всё ниже 0,6 м** — коробки, табурет, сумку, провода, инструмент. Плоскость лидара — 0,56 м от
пола, поэтому Nav2 и защита такого не видят, и робот в него заедет (#6972).

Дальше порядок — от безопасного к быстрому:

1. **Ось разворота на месте** (Мотор, Штурман; #6629, #6783): разворот 360° на 0,3 и 0,6 рад/с, след базы по `/odom`
   ICP → неподвижная точка на оси корпуса. Пол 21.12 (канал duty) — −0,02…−0,08 м, в настройках `-0.02` (#6728), сим
   с #6769 — −0,021. С набора №6 разворот Nav2 — 0,3 рад/с (#6788) при пороге сторожа от скорости d(w) (#6791), с №7 —
   штатный `Spin` вместо своего `TurnSpin` (#6845); стенд HIL №6 и №7: тупик 6 из 6, стопов сторожа 0. На полу
   подтвердить: ось как в симе и `spin_safety.max_rate` не меньше 0,3 рад/с — тогда настройки остаются; иначе решает
   владелец (снизить разворот или поднять `spin_stop_m`).
   Замер — `docker/main/scripts/rtabmap/rotation_axis.py`: крутит сам через вход twist_mux `/cmd_vel_web`, по
   обороту ICP в обе стороны. Пульт не вооружён (иначе `/joystick_lock` глушит вход), вокруг корпуса свободно
   ≥ 0,5 м:

   ```
   docker exec rtabmap /ros_scripts/ros_tool.sh -t 120 python3 /scripts/rotation_axis.py measure --drive 0.3 --save /tmp/axis_03.json
   docker exec rtabmap /ros_scripts/ros_tool.sh -t 90 python3 /scripts/rotation_axis.py measure --drive 0.6 --save /tmp/axis_06.json
   ```

   Годен — `"ok": true` (курс ≥ 270°, σ оси ≤ 1 см, невязка ≤ 2 см). `rotation_center_x.measured` — значение ключа
   `rotation_center_x` в `docker/main/config/nav2/nav2_params.yaml`, `spin_safety.max_rate` — до какой скорости
   разворота успевает сторож, `yaw_ratio.wheel_separation_suggested` — проверка калибровки `wheel_separation`.
   Без кручения скрипт только слушает (`measure --seconds 60`, крутят с пульта); запись разбирается заново
   `rotation_axis.py analyze <файл>`.
2. **Первый разворот ICP** (libpointmatcher, #6581): разворот 180° и обратно, поза после возврата против исходной —
   в симе 4–6 мм и 0,6° против 0,06–0,86 м на PCL.
3. **Скорость** (вопрос владельца 20.12): предложение — по A/B Кузнеца в симе (0,15 / 0,25 / 0,30 м/с) и счёту
   Мотора (линейный стоп защиты успевает до ~0,33 м/с); на полу — прямая 5 м на предложенной скорости и стоп
   защиты перед коробкой.
   **Сначала — как привод исполняет команду.** Пол 21.12 (канал duty, добавка `min_duty`): команда 0,10 м/с дала
   0,137, разворот 0,3 рад/с — 0,38. С набора №6 колёса в режиме `speed` — регулятор скорости vesc_nexus (#6778,
   #6733), колея 0,67; на кирпичах среднее колеса = команда (доля 1,00 на ±0,05 и ±0,10 м/с, Мотор 22.12), рывки ниже
   0,04 м/с сняты порогом холлов 50 eRPM. На полу ждём `b ≈ 1`, `a ≈ 0`; отдельно — ступени 0,025 и 0,05 м/с по ICP
   (отъезд дерева Nav2 — 0,025 м/с, Кузнец). Ток и поправку регулятора по колесу на ходу пишет строка
   `wheel_telemetry` в журнале `ros2-control` раз в 15 с (vesc_nexus 2.4.0, #4283). Прогон
   `docker/main/scripts/rtabmap/drive_calibration.py`, 2–3 мин в малом месте: ход 0,05/0,10/0,15/0,20 м/с
   туда-обратно по 0,25 м и разворот 0,2/0,3/0,4 рад/с на ±90° по ICP, через `/cmd_vel_web`; перед пуском —
   проверка места по скану (тесно — без хода или без разворота). Пульт не вооружён:

   ```
   docker exec rtabmap /ros_scripts/ros_tool.sh -t 240 python3 /scripts/drive_calibration.py measure --save /tmp/drive_calibration.json
   ```

   Итог — «настоящая = a + b·команда» для хода и разворота (множитель или добавка), eRPM/ICP на ходу (годится ли
   одометрия по eRPM, `DIFF_DRIVE_OPEN_LOOP=false`), база колёс по eRPM для неё и уход вбок по ICP. Уход — это
   ошибка курса лидара: с драйвером из #7051 ждём около 0,4°, потому что −7,7° в модели (#6728) сняты по старым
   углам лучей, верный курс — около −7,3°. Подтвердилось — поправить модель до съёмки карты (п. 5). Запись
   разбирается заново `drive_calibration.py analyze <файл>`.
4. **Глубина OAK-D, лицо и метка станции** (Сокол; #5790): человек стоит на 1/1,5/2/2,5/3 м по рулетке — дальность
   против `distance_m` и узнаётся ли лицо (расчёт — на 1,6–2,9 м); поза метки станции против рулетки. На каждой
   отметке —
   `docker exec vision-hailo /ros_scripts/ros_tool.sh -t 40 python3 /scripts/tape_check.py --seconds 20 --truth <м>`
   (рулетка — от камеры: медианы `person`, `face` и каждой метки `tag36h11:<id>`, ошибка против рулетки). Мерить на
   полу: узнавание зависит от высоты камеры, а на подставке она на ~0,7 м выше.
5. **Мастерская: карта и метки потолка за один проход** (Мотор, Сокол; #6774, #6760): пересъёмка карты (нынешняя
   снята 21.12 в 11:13–11:32Z, до правки курса лидара #6728, — он в ней повёрнут на +7,7°; метка 48 попала в один
   узел из 66) и рядом съёмка раскладки потолка нодой `ceiling_tags_survey_node` (#6798, край кадра 10° — #6801) в
   `/maps/<база>.tags.json`. Нода проверена на стенде 21.12: 5 меток из 5, центр — до 4 мм от истины мира. Потолочные
   100+ в граф rtabmap не идут (#6851).
   - **Сначала драйвер лидара из #7051, потом съёмка.** Прежний образ `lslidar` (`test-f067df2`) выпрямлял скан на
     поворотах наоборот и врал об углах лучей до 1,2° (#7044) — эта ошибка ушла бы в карту. Проверка на Main:
     `docker inspect lslidar --format '{{.Config.Image}}'` — тег другой.
   - **До съёмки — копия базы.** Тул сам кладёт рядом `<файл>.back`, но следующий же вызов — и «начни», и
     «продолжи» — его перезапишет, поэтому руками:
     `docker exec rtabmap cp -p /maps/place-masterskaja.db /maps/place-masterskaja.db.bak-<дата>`.
   - **Метка на стене** — любая из меток владельца (tag36h11, чёрный квадрат 11,9 см, номер до 99): на стене, куда
     робот смотрит со своего места, центр на 0,8–1,0 м от пола. Висящую на 1,53 м камера с пола видит только с
     ~1,45 м, у верхнего края кадра. Метка обязана висеть неподвижно. 48 — на полотне двери (22.12): откроют дверь —
     и поза прыгнет, ориентиром она не служит.
   - **Какие метки идут в граф**, говорит `RTABMAP_TAG_IDS` в `docker/main/.env`. До номеров от владельца там все 0–99,
     кроме 48 и потолочной 79; назовёт стенные — оставить только их, через запятую. Правится в репозитории: выкатка
     возвращает чекаут платы к своему коммиту, и строка, вписанная на роботе руками, живёт до неё. Если карту снимать
     раньше выкатки — та же строка на Main и, из `docker/main`,
     `bash ../../scripts/deploy/deployed_env.sh exec docker compose up -d --pull never --no-deps rtabmap`. Проверка — в
     журнале `rtabmap` строка `ориентиры карты — метки …`.
   - **Погас посреди съёмки** — после включения «продолжи съёмку» (`start_mapping`, `new_location=false`): пишет в ту
     же базу, снятое остаётся. «Начни съёмку» с тем же именем стирает файл. Обе команды проверены на роботе 22.12.
   - **Раскладка потолка снята** — можно включить перелокализацию по меткам (#5896): `CEILING_RELOCALIZATION_ENABLED`,
     порядок — `docs/runbooks/ceiling-tags-survey.md`, «Включить перелокализацию».
6. **Цели Nav2** (Кузнец, план — [#6733](https://github.com/krikz/rob_box_project/issues/6733#issuecomment-7936883462)) —
   только в новой карте. С подставки робота снимают выключенным, и в прежней карте он себя не найдёт: сторож позы
   сдвигает запись на путь по колёсам, а перенос на руках колёса не видят.

#### После приёмки: опыты на стенде (не в первое испытание)

Каждый — отдельным заходом, меняется что-то одно; порядок такой:

1. **«Лёгкий» перенос доработок против голого Nav2 1.5.4** (#6411: из исходников только `nav2_controller` и
   `nav2_navfn_planner`; голый 1.5.4 — образ `nav2` набора `test-9802613`). Меняется один образ `nav2` — тег
   называет Боцман; сцены и подписи — раздел 5.
2. **Ход назад вдоль стены** (#6490): `FollowPathBackUp.PathAlign.forward_point_distance` +0.20 против −0.20. Сцена
   `back_up` стенда разворотов (`docs/runbooks/hil-turns.md`) и ход назад 2 м вдоль стены, по три прогона на знак.
   Настройка идёт томом: меняется чекаут Main Pi, не образ. В симуляторе — 2 ходки из 6 против 6 из 6
   (`docs/research/2026-12-20-dwb-reverse-alignment-point.md`).
3. **RPP вместо DWB** — только по слову владельца и после п. 1–2. В симуляторе на 1.5.4: 25 целей из 25 и цели с
   предповоротом 4 из 4, времена как у DWB, смен знака угловой скорости 0–0.36 на метр против 7–15.

## 5. Доработки Nav2: нужны ли они на 1.5

Шесть доработок перенесены на 1.5.4 (#6411). Образ `nav2` собирается с **«лёгким» набором** (`NAV2_PATCH_SET=light`,
по умолчанию): четыре доработки `nav2_controller` и `nav2_navfn_planner`; две доработки карты и отъезда
(`costmap_publish_on_clear`, `behavior_costmap_freshness`) — только в `NAV2_PATCH_SET=full`. Голый 1.5.4 для
сравнения — образ `nav2` набора `test-9802613` (опыт 1 после приёмки, раздел 4.5). По каждой
стенд отвечает на один вопрос: воспроизводится ли на Nav2 1.5 беда, ради которой она сделана. Путь каждой беды в
коде 1.5.4 (со строками) и то, что проверено без стенда 20.12, — `docs/research/2026-12-20-nav2-1.5.4-patch-bugs.md`
(Сокол). Две беды воспроизведены без стенда 20.12, третья (`navfn_refuse_unknown_tail`) — в симе 21.12; на них
время стенда не тратим.

После каждого прогона стенда (лестница 4.5, сцены `scripts/hil/turns/run_turn.sh`, повтор Depot) счётчик подписей
по журналу `nav2` — ничего не меняет, только читает:

```
python3 scripts/hil/nav2_patch_signatures.py <каталог прогона>/nav2.log --events
# → NAV2_SIGNATURES aborts=… swallowed=… double_abort=… stock_progress=… stock_progress_30s=… stuck_fast=…
#   patience=… extraction_exhausted=… plan_from_potential=… backups=… backup_instant_collision=…
#   backup_since_clear_min=…
```

| доработка | беда | на 1.5.4 без стенда (20.12) | условие и команда на стенде | беда есть | беды нет | итог |
|---|---|---|---|---|---|---|
| `navfn_gradient_origin` (#4682) | путь у стены Depot не строится («Failed to create a plan from potential») | **воспроизведена**: снимок #4682 через `calcPath()` 1.5.4 — `result=0 npath=4000`; с патчем — путь до цели | не нужен; счётчик — попутно | `extraction_exhausted` > 0 | — | **остаётся**: воспроизведена без стенда. На стенде 20.12 (12 прогонов `dead_end`) `extraction_exhausted` = 0 — сцена не про неё |
| `controller_stuck_against` (#5003, #5512, #5551) | корпус упёрся и стоит до 30 с (в #5003 — до срока 200 с), отъезд не запускается | **воспроизведена**: `controller_server` 1.5.4 в синтетическом мире (`scripts/nav2/controller_image_check/`) — три сцены со стеной рвутся только через 30 с; перенос #6411 — через 5,1 с | только ход дерева после срыва: `dead_end`, `run_turn.sh turn_out`, счётчик | `stock_progress_30s` > 0 — корпус стоял весь срок чекера | — | **остаётся**: стенд 20.12, `dead_end` ×12 — голый 1.5.4 `stock_progress_30s` = 7 на 6 прогонах, «лёгкий» 0 при `stuck_fast` = 27. Цель не берут оба: побег упирается (`Collision Ahead`). Позже — плагином #6500 в `CompositeProgressChecker` |
| `controller_progress_abort` (#4694) | отказ контроллера не доходит до дерева, цель висит до срока клиента | беда по коду (`work()` тот же); на стенде редка: в 187 журналах декабря 0 срывов с ожидающей целью из 1097 | любой прогон со срывами `FollowPath`, счётчик | `swallowed` > 0: после `Aborting handle` снова `Received a goal` без очистки карты | не доказывается: «0» ничего не значит | **остаётся по коду**: `swallowed` = 0 на 12 прогонах стенда 20.12 — не доказывает |
| `navfn_refuse_unknown_tail` (#4771) | путь до цели проложен через неизвестное за стеной, которую лидар уже видел (Depot 17.11: цели M1 / M4 / R3 стояли за стеной зала) | беда по коду: 1.5.4 путь не проверяет и ничего не пишет; **воспроизведена** в симе 21.12 (абзац «Сим 21.12» ниже) | Depot, свежая карта, **цель за стеной** — координаты до переноса точек на пол (`5469624b8`, 17.11): M1 (−6,0; 4,0), M4 (−6,0; −4,5), R3 (−9,0; 4,0), файлом точек `ROUTE_GOALS_FILE` для `route.py`. Нынешние M1 / M4 / R3 стоят на полу и условия беды не создают. Прогон и bag: `M1_REPEAT_OUT=<каталог> M1_REPEAT_GOAL=<M1\|M4\|R3> bash scripts/hil/repeat/run_m1_repeat.sh` (bag с `/plan` и глобальной картой), затем на песочнице `docker run --rm --network none -v <каталог>:/data -v <чекаут>/scripts:/scripts:ro --entrypoint bash $HIL_SIM_IMAGE -c 'source /opt/ros/lyrical/setup.bash && python3 /scripts/hil/diagnostics/plan_tail_check.py /data/bag --events'` | `blocked` > 0; на образе с доработкой («лёгкий» набор) путь отклоняется и в bag не попадает — тогда в `nav2.log` «refusing path whose tail…» (код 208) | `blocked` = 0 на всех путях и ни одной строки «refusing…»; по 2 прогона на точку | **беда есть, доработка её не ловит**: сим 21.12 на голом 1.5.4, цели за стеной — 7 прогонов из 7 `TIMEOUT` 200 с, а правило доработки не сработало бы ни на одном из 1162 путей (`blocked` = 0). Нынешние M4, R3, M1 на стенде 21.12 (набор №3) взяты 3 из 3 — они на полу, условия беды не было. Что делать с доработкой — #6753. **22.12:** доработка снята (#6852), беду закрывает сторож продвижения #6803 (стенд №7: снята на 169 с) |
| `costmap_publish_on_clear` (#5101) | отъезд отменяется своей проверкой столкновения через 1–20 мс после очистки карты: читает копию со стеной, колёса не крутятся | окно в коде есть, но дерево ждёт 1 с между очисткой и отъездом (`CostmapRefills`): копия обновляется штатно, если `costmap_raw` публикуется не реже раза в секунду | сцена с отъездами (`dead_end`); на Main Pi во время сцены `docker exec nav2 /ros_scripts/ros_tool.sh -t 60 ros2 topic hz /local_costmap/costmap_raw`; счётчик | `max` > 1,0 с или `backup_since_clear_min` < 1,0 с | `max` < 1,0 с, ожидание ≥ 1,0 с | **беды нет**: 10 замеров в `dead_end` 20.12 — `max` 0,61–0,71 с ≤ 1,0, ожидание ≥ 1,011 с. В сборку не возвращаем |
| `behavior_costmap_freshness` (#5003, стенд 12.12.2026) | отъезд едет по устаревшей копии карты: 17 попыток вдавили корпус в стену на 0.10 м | то же: беда — только при паузе публикации карты дольше 0,6 с | тот же замер | `max` > 0,6 с | `max` < 0,6 с | **по порогу — есть, впритык**: те же 10 замеров, `max` 0,61–0,71 с > 0,6 при периоде публикации 0,5 с (2 Гц). Отъезды отказывают и при свежей копии: корпус зажат. Решение 20.12: в сборку не возвращаем, порог строки пересмотреть (> 1,0 с) до следующего замера. Своя `costmap_freshness_tolerance` 0.6 на таких паузах отказывала бы зря |

Беда воспроизвелась — доработка остаётся (для двух доработок карты — сборка `NAV2_PATCH_SET=full`). Не
воспроизвелась за оговорённое число попыток —
доработка и её тесты снимаются. Число попыток на сценарий назначается до прогона, не после. Третий исход этим
правилом не покрыт: беда есть, а доработка её не ловит (`navfn_refuse_unknown_tail` на 1.5.4) — решение в #6753:
беду закрыл сторож продвижения к цели (#6803, стенд №7 — цель за стеной снята на 169 с), доработка снята (#6852).

**Стенд 20.12, 15:00–15:39Z (опыт 1 после приёмки).** Сцены `back_in` и `turn_out` мира `dead_end`, по 3 на образ:
«лёгкий» (`test-f067df2`), затем голый 1.5.4 (`test-9802613`, оверлей `TURNS_MAIN_COMPOSE` только для `nav2`).
Итог по строкам — в столбце «итог» выше. Числа по прогонам и где сдаётся дерево — доска KEK 20.12 15:05Z, 15:13Z,
15:37Z (Кузнец). Сырьё — каталоги `s5/light/` и `s5/bare/` прогона оператора, по одному на сцену (`nav2.log`,
`cmd.csv`, `result.json`), и 10 замеров `costmap_raw`. Depot M1/M4/R3 и `plan_tail_check.py` — в следующее окно.

**Стенд 21.12, 09:39–10:20Z (Depot, нынешние M4 / R3 / M1).** Набор №3 (`nav2` «лёгкий», доработка #4771 в
образе), сим `rob_box_sim:hil-lyrical-3930482`, свежая карта, боевые 0,15 м/с. Каталог Depot под Lyrical на песочнице —
`/home/ros2/rob_box_hilvideo_lyrical` (`HIL_SANDBOX_REPO`). M4 — 49,7 с, ошибка по истинной позе 0,243 м; R3 — 37,5 с,
0,187 м; M1 — 48,2 с, 0,251 м (успех Nav2, метка стенда `OUTSIDE_TOLERANCE`, приёмка 0,32 м — PASS). Восстановлений
и `Collision Ahead` — 0. `plan_tail_check.py`: путей 1 / 5 / 3, `blocked` = 0.

Беду #4771 этот круг не проверял. 17.11 (bag `depot4694_20261117T1235Z`) точки стояли за стеной зала — M1 (−6,0; 4,0),
M4 (−6,0; −4,5), R3 (−9,0; 4,0): все три кончились `TIMEOUT` 200 с в 2,2–5,9 м от цели (`route.log` того прогона), и в
тот же день их перенесли на пол (`5469624b8`). На нынешних точках клетка цели к моменту плана уже известна (стоимость
29–68), 7 путей из 9 не касаются неизвестного, у двух — 1–2 клетки у самой цели, клеток стены (253/254) на путях нет.
В журналах `nav2` в Loki с 18.12 (165 целей, из них 29 на Lyrical) строки «refusing…» нет ни разу. Числа — доска KEK
21.12 10:21Z, 10:23Z, 10:32Z (Кузнец).

**Сим 21.12, 14:06–14:47Z (цели за стеной, голый 1.5.4).** Чистый сим на песочнице, без стенда и робота: образ
`rob_box_sim:hil-lyrical-3930482` (NavFn штатный `1.5.4-1resolute`, строки отказа в библиотеке нет), конфиг
`f08d282b4`, мир Depot, картография с пустой базы, цели — `scripts/hil/video/depot_behind_wall.goals.yaml`.
Семь прогонов, все `TIMEOUT` 200 с:

| глобальная карта | цели | до цели в конце, м | проехал, м | восстановлений | путей | `blocked` |
|---|---|---|---|---|---|---|
| только скан (`SIM_GLOBAL_MAP=none`, как 17.11) | M1 ×2, M4, R3 | 3,0 / 4,5 / 3,6 / 6,0 | 22–26 | 0 | 645 | 0 |
| скан + карта rtabmap (`static`, как на роботе) | M1, M4, R3 | 16,6 / 23,4 / 17,8 | 26–28 | 7 / 1 / 8 | 517 | 0 |

Беда на 1.5.4 есть: путь каждую секунду перестраивается через неизвестное, робот бродит до срока; на боевом конфиге
первый путь — 47–80 м (число точек × 0,05 м) при 7–10 м по прямой, и робот уезжает искать обход. Доработка её не
ловит: клеток стены (253/254) под точками пути нет ни в одном из 1162 путей, правило «неизвестное после клетки стены»
не сработало бы ни разу. Причина — в 1.5.4 путь NavFn идёт по центрам клеток; на записи 17.11 (Nav2 1.1.20) клетки
стены были под 209 путями из 615, а после сдвига точек на полклетки к центрам — под 50. Пути 1.5.4, сдвинутые на
полклетки обратно, «задевают стену» в 91 из 167 и 165 из 165 случаев. Карточка с таблицей по прогонам и направлениями
нового правила — #6753; сырьё — доска KEK 21.12 14:49Z (Кузнец).

Три попытки до этого круга не дошли до цели по причинам вне Nav2: в Lyrical `ros2 bag record` берёт темы только через
`--topics`, а список имён параметров из Git Bash приходил с CRLF (оба — #6701); третья — `runvideo.sh` без бита запуска
в новом каталоге песочницы.

## 6. Откат (Боцман, консоль — Шкипер)

Решение об откате одно на весь граф. Поводы: любой отказ из раздела 4; робот не отвечает на мостике дольше пяти
минут; выкатка переключения остановилась после того, как сняла хотя бы один стек; владелец сказал «стоп».

| № | что | команда |
|---|---|---|
| 1 | возврат трёх плат | `gh workflow run "L-Deploy and Verify.yml" --ref rollback/humble-<дата> -f environment=staging -f registry_source=local -f restart_scope=all -f triggered_by_agent=vector2 -f triggered_by_reason="Lyrical: откат испытания"` |
| 2 | консоль площадки | Шкипер: тег Humble, 2–3 мин |
| 3 | данные | только если Humble не открыл своё — команды под таблицей. Снимок — тот, что сняла выкатка переключения: `switch-humble-to-lyrical-<номер её прогона>`; какие снимки лежат на плате — `bash ~/rob_box_project/scripts/deploy/data_snapshot.sh list` |
| 4 | проверка отката | мой `postdeploy_probe` на коммите точки возврата: контейнеры, ядро диалога, пульт 20 Гц; сверка со снимком состояния (те же образы, те же `healthy`) |

Что делает выкатка отката. Она идёт workflow из коммита точки возврата (поэтому строка 0 подготовки): предпроверка
пинов Humble в реестре (их держит указатель `rollback`, строка 2) → «Distro switch check»: lyrical → humble → чекаут
плат на точку возврата, Pull (секунды: образы Humble лежат на платах, строка 3) → снять стеки Main → Sound → Vision,
после каждой — снимок данных `switch-lyrical-to-humble-<номер прогона>`: то, с чем работал Lyrical, тоже сохраняется →
поднять Vision → Sound → Main на Humble. Плата, на которой стек уже не работает (переключение остановилось на
полпути), в сверке даёт «стек не работает» и возврату не мешает; если не работает ни одна — возврат идёт как обычная
выкатка с `restart_scope=all`.

Возврат данных платы — на самой плате, по одной:

```bash
cd ~/rob_box_project/docker/<плата>
bash ../../scripts/deploy/deployed_env.sh exec docker compose down --remove-orphans --timeout 20
docker ps -aq --filter label=com.docker.compose.project=<плата>   # пусто; остаток (сервисы профилей) — docker rm -f
bash ../../scripts/deploy/data_snapshot.sh verify switch-humble-to-lyrical-<номер прогона> <плата>
bash ../../scripts/deploy/data_snapshot.sh restore switch-humble-to-lyrical-<номер прогона> <плата>
bash ../../scripts/deploy/deployed_env.sh exec docker compose up -d --pull never
bash ../../scripts/deploy/deployed_env.sh exec docker compose --profile monitoring up -d cadvisor promtail
bash ../../scripts/deploy/deployed_env.sh exec docker compose --profile sensors up -d sensor-bridge   # только Sound Pi
```

Три последние строки — то же, чем стек поднимает выкатка: основной набор, агенты мониторинга и мост платы датчиков
идут разными вызовами, одним `up -d` профили не поднимаются.

`restore` при работающем стеке отказывает и ничего не меняет. Нынешние каталоги он не удаляет: они переезжают в
снимок, в `replaced-<время>/`, так что и возврат можно вернуть. Базы SQLite встают согласованной копией из снимка.
Чтобы вернуться ровно в состояние «до» — вернуть данные на всех трёх платах.

Время: 6–8 минут без скачивания — образы Humble лежат на платах (строка 3 подготовки, поэтому она обязательна; без
неё откат качает набор с katana десятки минут). Выкатка отката сама вернёт шлюзу площадки правила Humble: шаг
«Site gateway follows the checkout» сверяет конфиг с чекаутом и пересоздаёт шлюз.

После отката на платах лежат оба набора. Набор Lyrical держит список `lyrical-<коммит>`: вторая попытка скачивать
его не будет. Списки удержания, снимки, ветка и указатель `rollback` не убираются до конца испытаний. Потом:
`bash ~/rob_box_project/scripts/deploy/image_hold.sh release <имя>` на каждой плате (образы без контейнеров уберёт
следующая выкатка), снимки — из `~/robbox-snapshots`, ветка `rollback/humble-<дата>` — с GitHub.

Не проверено на роботе: `restore` (нужна остановка платы), выкатка отката целиком, читает ли Humble базу RTAB-Map и
память голоса после работы Lyrical с ними. `take` и `verify` проверены 20.12 на трёх платах при работающих стеках.

## 7. Что записываем

В каталог испытания: снимок до, журналы трёх плат и консоли за время испытания, итог каждой ступени раздела 4 и
каждой строки раздела 5 с числами (время, восстановления, пропуски такта, доля ядра). Итог — комментарием в эпик
и владельцу простыми словами.

### 7.1. Итог 20.12.2026

Робот на кирпичах. Два захода, итоги — в эпике #6302 (комментарии 7886278108 и 7887758431).

| заход | набор | итог |
|---|---|---|
| 1, 10:40–11:37Z | `test-0f996a7`, `trial/lyrical-0f996a7` | 4.1 отказ: `vesc_nexus.write()` вычитал время steady-часов менеджера контроллеров Lyrical из ROS-времени — исключение на первом такте (#6537). 4.2 отказ: OAK-D-LITE — depthai v3 без `/run/udev` не видит камеру после загрузки, драйвер нужен компонентом, моно 640×480 (#6540). 4.5 ступень 3: менеджер контроллеров Gazebo брал боевой URDF с `/robot_description` (#6541). 4.3 и 4.4 — норма. Откат начат 11:32Z и по слову владельца отменён до снятия стеков |
| 2, 12:53–13:52Z | `test-f067df2`, `trial/lyrical-f067df2` | 4.1–4.4 — норма (живой голос, лицо, руль на кирпичах); 4.5 — 10/10 на стенде: две цели через проёмы 0,90/0,95 м, `turn90` 49,2 с без восстановлений, отмена с хоста, `controller_server` 24,5 % ядра |

Открыто после испытания: нагрузка Main выше Humble (load average 8–12 на 4 ядра; `icp_odometry` 65–100 % ядра — в образе
`rtabmap` нет libpointmatcher, ICP на PCL; `planner_server` 33 % без целей — окно глобальной карты 120 м; `odom_tf_ahead`
19 %). До езды по полу — разобрать.

### 7.2. Наборы с `develop` после перевода (с 21.12.2026)

| набор | ветка → сборка, выкатка | что повёз | итог |
|---|---|---|---|
| №6 | `trial/lyrical-398f599` — сборка 50881864493, выкатка 50889765315 (21.12, 20:17–20:22Z) | первый набор с `develop`: режим `speed` и колея 0,67 (#6778), разворот Nav2 0,3 и сторож d(w) (#6783), рация `/radio` (#6786), ядро 0.7.197 | Critical 0; 4.1–4.4 норма (4.3 — снятая плата датчиков), 4.5 на стенде 12/12. Не встала запись загрузки — шаг хостовых файлов не шёл на `trial/*` → #6804 |
| №7 | `trial/lyrical-7619a50` — сборка 50943593316, выкатка 50948605791 (22.12, 01:52–01:59Z) | сторож продвижения к цели (#6803), штатный `Spin` вместо `TurnSpin` (#6845), vesc_nexus 2.4.0 с `wheel_telemetry`, раскладка меток потолка (#6802), кормушка потолка RELIABLE (#6834), ядро 0.7.201, уборка | Critical 0; первая выкатка с хостовыми файлами на `trial/*`: на Vision замаскированы snapd, ModemManager, udisks2, apport (#6808). 4.1–4.4 норма, Nav2 18/18 |
| №8 | `trial/lyrical-86d3119` — сборка 50974864124, выкатка 50981376218 (22.12, 05:29–05:36Z) | `perception` и `teleop` берут ядро диалога пакетом по пину (#6864), пак партитур 2026.12.22.1 с читаемыми названиями (#6855), Nav2 без `navfn_refuse_unknown_tail` (#6852), трек с тишины через 0,5 с (#6866), ядро 0.7.202 | Critical 0; 4.1 и 4.3 норма (4.3 — снятая плата датчиков), рантайм-аудит — новых находок 0 |
| №9 | `trial/lyrical-f9d8b10` — сборка 51027027863, выкатка 51036226069 (22.12, 10:38–10:43Z) | статический слой катящейся карты — по габариту карты (#6908), `odom_tf_ahead` и `proximity_guard` читают одометрию отводом (#6906, #6910), проверки консоли §4.4 — шагом выкатки (#6891) | 4.1 и 4.3 норма; `odom_tf_ahead` 5,3 % ядра (было 12,7–13,7), `proximity_guard` 7,5 % (было 16,0–16,3); рантайм-аудит зелёный |
| №10 | `trial/lyrical-2dba618` — сборка 51053397130, выкатка 51055930153 (22.12, 12:20–12:25Z) | гашение контроллера одним кругом (#6914), предупреждение о старой одометрии в `proximity_guard` (#6913), нагрузка Main за окно (#6918) | прогон красный из-за одной строки TF на старте `icp_odometry` (#6926, проверка исправлена #6927), робот в норме; 4.1, 4.3, 4.4 норма |
| №11 | `trial/lyrical-7c37bab` — сборка 51078458446, выкатка 51080933886 (22.12, 14:21–14:26Z) | анкеры RetinaFace один раз на процесс (#6929) | 4.1 FAIL 0, рантайм-аудит зелёный |
| №12 | не выкачен: сборки 51101178320, 51161117220, 51168546667, сухие прогоны 51166153449, 51171576312 | — | содержимое ушло в №13 |
| №13 | `trial/lyrical-a96edd7` — сборка 51278501852, выкатка 51282825916 (23.12, 08:06–08:12Z) | vesc_nexus 2.5.0 (#6969), время и углы лучей `/scan` (#7051), сторож близости тормозит по пути остановки (#7022), «стой» кончает поворот, шаг и вызов тула (#7019, #7024, #7032), луч без возврата чистит карты (#7048), слой карты предметов (#7009), живой сет (#6949), ядро 0.7.231 | 4.1–4.4 норма (4.3 — плата датчиков); отставание `/odom` 129 → 32 мс |
| №14 | `trial/lyrical-3f7ddb0` — сборка 51407615084, выкатка 51414288858 (23.12, 19:04–19:10Z) | vesc_nexus 2.5.1 — знак тока (#7087), «стоп» из чата и вопрос «Поехали?» (#7103), «СТОП» с мостика (#7082), «как моторы?» (#7084), вид «глазами робота» (#7091), панель «КОД» (#7074), `base_footprint` на полу (#7081), ядро 0.7.234 | 4.1 и 4.2 FAIL 0; ночной стенд: стоп за 0,55 с, «СТОП» с мостика 157 мс |
| №15 | `trial/lyrical-85d65ec` — сборка 51464494876, выкатка 51471250736 (24.12, 00:15–00:24Z) | планировщик на Дейкстре (#7117), «за мной» держит своего среди людей (#7107), «сыграй X» — заказ кодом (#7116), хор по нотам (#7112, пак #7113), роутер Main наружу не ходит (#7114), ядро 0.7.237 | 4.1 и 4.2 FAIL 0, 4.3 норма; первый прогон 4.1 — ложный отказ строки 1: уборка сняла образ-близнец вместе с тегом набора (→ #7124) |
| №16 | `trial/lyrical-499f055` — сборка 51513438278, выкатка 51516800960 (24.12, 05:20–05:26Z) | записная книжка маршрута (#7122), описания и клички предметов карты (#7127), сет в образе диджея (#7130), лицо связывается с безымянным голосом (#7129), ядро 0.7.240 | 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков |
| №17 | `trial/lyrical-e082674` — сборка 51553171214, выкатка 51562151839 (24.12, 10:07–10:13Z) | Yandex слушает фразу целиком первым проходом (#7120), голос узнаёт CAM++ (#7135), новая песня хора за 20–30 с (#7133), клички предметов от человека (#7132), «сыграй X» подтверждает мелодия (#7137), ядро 0.7.242 | 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков |
| №18 | `trial/lyrical-4f28379` — сборка 51598605629, выкатка 51603836824 (24.12, 14:22–14:28Z) | предметы карты в разговоре (#7143), «сыграй X и спой» (#7141), играет названное, а не похожее (#7145), кличка — только в рассказе о человеке (#7146), мимика под хор (#7147), ядро 0.7.248 | 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков |
| №19 | `trial/lyrical-5e792b3` — сборка 51661260662, выкатка 51663987038 (24.12, 20:44–20:50Z) | «сочини и спой хором» (#7161), «на пять минут» — срок пьесы (#7150, #7158), названная пьеса вместо похожей (#7157), чтение уступает заказанной песне (#7159), смотритель логов — одна карточка (#7148), ядро 0.7.253 | допуск `post` — замечаний нет; хор проверен живьём |
| №20 | `trial/lyrical-c004259` — сборка 51735843392, выкатка 51742133981 (25.12, 06:47–06:52Z) | 77 русских песен и заказ группой (#7168, #7173), точный срок хора и свои слова (#7172), стены и снимки предметов карты (#7163, #7170), предупреждение о плане — только о медленном (#7166), названия без каталожного мусора (#7169), ядро 0.7.258 | 4.1 и 4.2 FAIL 0; прогон красный из-за обрыва связи с роботом на 80 с посреди проверок (#7176 → #7180) |
| №21 | `trial/lyrical-d4456e5` — сборка 51773432193, выкатка 51776632187 (25.12, 11:18–11:23Z) | сеты играют наши песни (#7184), песни хора на три четверти (#7179), хор группы каждый раз другой (#7175), «сыграй Листа» (#7178), дальномеры у пола выключены до железа (#7177), выкатка ждёт плату при обрыве связи (#7180), ядро 0.7.259 | 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков; прогон красный из-за одной сетевой ошибки бота Telegram на старте (#7185) |
| №22 | `trial/lyrical-38be807` — сборка 51828771624, выкатка 51830592703 (25.12, 18:39–18:44Z) | первая выкатка со входом на платы по ключу (#7186, #7188), «Billie Jean», «Мэри Поппинс» и «музыка из фильма X» играют названное (#7187, #7190, #7194), обрыв связи бота с Telegram — предупреждение, а не поломка (#7195), память сторожа о ящике у пола — выключена до железа (#7181), ядро 0.7.259 | прогон зелёный; 4.1, 4.2 и 4.4 FAIL 0; 4.3 — только плата датчиков; заказы музыки живьём — 6 из 6 |
| №23 | `trial/lyrical-9dc094b` — сборка 51859390431, выкатка 51861561292 (25.12, 23:04–23:10Z) | способ играть словами и отдельный заказ посреди сета (#7208, #7211), «добавь баса» под готовой записью (#7213), песню в вечер вживую поёт сам робот (#7217), «сыграй Queen» — песня исполнителя (#7210), файл песни в чат (#7220), мебель и стены на плане (#7216, #7219), выкатка сверяет ключи плат (#7214), ядро 0.7.261 | прогон зелёный; 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков |
| №24 | `trial/lyrical-0611fff` — сборка 51884526976, выкатка 51888016265 (26.12, 03:05–03:15Z) | пьеса играет в своём размере, вальсы и 6/8 (#7228), английские названия узнаются по звучанию (#7227), память ответов модели и готовые ответы на 343 частых заказа (#7223, #7231), 24 новые песни (#7225, #7232), аккорды под мелодию (#7226), хор с затакта и голосом темы, пак партитур 2026.12.26.1 (#7230), лицо спит ночью (#7229), ядро 0.7.263 | прогон зелёный; 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков; заказы музыки без звука — 16 из 16 |
| №25 | `trial/lyrical-45d8a73` — сборка 51902016910, выкатка 51904510431 (26.12, 05:42–05:50Z) | «следующий трек» под сетом (#7245), «продолжай сет» тем же способом (#7243), хор поёт слова песни (#7241), пьеса начинается с темы (#7237), под бочкой — сильная доля песни (#7242), длинная пьеса — волной, ядро 0.7.272, пак партитур 2026.12.26.2 | прогон зелёный; 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков; вслух: «турецкий марш», «вальс цветов», хор, песня файлом в чат |
| №26 | `trial/lyrical-ed85c8e` — сборка 51912589650, выкатка 51917564980 (26.12, 07:47–07:55Z) | битбокс (#7251), хор поёт прочитанное (#7247), живой сет со второго трека играет рисунки с начала (#7249), «следующий трек» посреди заказанной песни возвращает сет (#7252), «чередуй» с первого трека (#7255), ядро 0.7.277 | прогон зелёный; 4.1 — FAIL 0 со второго прогона (в первом, через три минуты после запуска, отстала одометрия); 4.2 FAIL 0; 4.3 — только плата датчиков; вслух: новогодний живой сет, возврат к сету, битбокс, рэп → хор |
| №27 | `trial/lyrical-1f84519` — сборка 51924274377, выкатка 51927999279 (26.12, 09:26–09:31Z) | рэп держит такт, «под битбокс» и голосом Химеры (#7262), «вернись к сету» (#7258), робот говорит, что ставит (#7259), музыка из 72 игр (#7263), чёрный кадр — не лицо (#7256), ядро 0.7.281 | прогон зелёный; 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков; вслух: рэп под битбокс, Химерой и а капелла, «стоп» отменяет хор, который ещё готовится, возврат к сету; голосовой акт `core_pin_live_v1` — PASS 5 из 5 (51933446856), первый прогон со входом по ключу |
| №28 | `trial/lyrical-13efe0f` — сборка 51946385271, выкатка 51951098658 (26.12, 12:59–13:06Z) | кавер зовётся кавером, «робокс, робокс» посреди фразы — зов, имя голоса — не тема рэпа, «о» → «а» в пении (#7273), народные песни хором со словами (#7272), «Ставлю «South Park»» (#7266), сторож близости говорит своё состояние при старте (#7267), ядро 0.7.287 | прогон зелёный; 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков; вслух: кавер из «Южного парка», рэп Химерой про кота, хор «Калинка» (ещё старая запись), «робокс робокс» посреди фразы |
| №29 | `trial/lyrical-4eb8228` — сборка 51969019925, выкатка 51973595668 (26.12, 16:14–16:27Z) | лицо из клипа: один рот, живые глаза, цветы, сердца, слёзы (#7277), столбики эквалайзера по настоящей музыке (#7274), звери поют мелодию и рэп хором (#7278), ранний ответ — выключен (#7279), ядро 0.7.289 | прогон зелёный со второго раза (гонка в тесте, #7286); 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков; вслух: клубный сет и «выключи музыку», `/voice/music/levels` 15,6 кадра в секунду, лицо рисуется за 2,2–2,7 мс |
| №30 | `trial/lyrical-d1c2622` — сборка 51976145456, выкатка 51978814508 (26.12, 16:57–17:03Z) | губы под речь и пение (#7280, #7281, #7284), фон вокруг не держит просьбу открытой (#7282), звери по желанию, а не в военных песнях (#7283, #7285), ядро 0.7.289 | прогон зелёный; 4.1 — FAIL 1 на именах тегов: на Main не сменилось ничего, проверка исправлена, с ней FAIL 0; 4.2 FAIL 0; 4.3 — только плата датчиков; вслух с колонки katana: «который сейчас час» и следом 16 с чужого разговора — первый звук через 7,3 с (на №29 — через 25 с, когда разговор кончился), в тишине 6,2–7,0 с; губы — 297 окон из 297 под речь, 1651 под «Калинку» |
| №31 | `trial/lyrical-df2ee0b` — сборка 51985152669, выкатка 51989980892 (26.12, 18:29–18:35Z) | «пусть слон споёт», «насвисти калинку», рэп толпой, зверь подаёт голос в рэпе (#7287, #7290), ранний ответ, вторая версия — выключен (#7291), ядро 0.7.291 | прогон зелёный; 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков; вслух: «который сейчас час», «выключи музыку» — 7,0–7,3 с до первого звука; ранний ответ до выкатки пробовали горячей заливкой на №30: 4,4–5,0 с в тишине, 4,7 с в шуме |
| №32 | `trial/lyrical-a71d2de` — сборка 52047282449, выкатка 52059867115 (27.12, 04:59–05:05Z) | «что тут написано?» — читает таблички и помнит, где они висят (#7312, #7317, #7341), маршрут слушает человека: «не надо туда ехать», «поезжай лучше в холл», «далеко ещё?» (#7319, #7335, #7340), «диван у кухни» — не тот, что за стеной (#7314, #7316, #7320), «отвечай звуками» — зверями (#7318), песня файлом — со своими словами (#7293), ранний ответ включён на пробу (#7296), ядро 0.7.307 | прогон зелёный; 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков; вслух с колонки katana: «который сейчас час» — 5,6 с до первого звука, «выключи музыку» — 6,5 с (на №31 — 7,0–7,3); «что тут написано?» — в кадре мастерской надписей нет, так и сказал, через 11 с; на стенде этажа — ступени 4–7 и 10 FAIL 0, слепая 9 из 9, чтение и подъезд к табличкам — `hil-vision.md` §5.1, «поезжай лучше сразу в холл» — 2 из 3: раз остановился и не поехал (ядро 0.7.316) |
| №33 | `trial/lyrical-64326f5` — сборка 52069340305, выкатка 52071772545 (27.12, 06:56–07:01Z) | к прочитанной табличке можно ехать сразу, обрезанная краем кадра на карту не ложится (#7358), «изобрази слона» — крик сразу (#7345), «отвечай словами» выключает режим звуков (#7354), готовая песня вместо сочинения (#7355), «который час» — кодом, чат и ТАРС не берут факты того, кто говорил рядом (#7347), загрузка плат у ТАРС (#7351), ядро 0.7.313 | прогон красный: TF у `nav2` в минуту, когда выкатка пересоздала `ros2-control` и `robot-state-publisher`, — робот в норме (→ #7364); 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков; вслух с колонки katana: «который сейчас час» — 2,2 с до первого звука, «выключи музыку» — 4,1 с (на №32 — 5,6 и 6,5); крики, звуки и сказка с музыкой — 6 из 6 (Камертон) |
| №34 | `trial/lyrical-6940e85` — сборка 52091267186, выкатка 52095586592 (27.12, 10:34–10:40Z) | поездка с подтверждением — «всегда спрашивай» и «не переспрашивай», слова по дороге, «подожди» и «поехали» (#7369), погода, новости и курсы — живым поиском, сегодняшнее число знают все агенты (#7373), чат Telegram называет, кто рулит, рация доходит целиком (#7372), ответ ТАРС шлему и консоли в чаты не попадает (#7371), переход TF при пересоздании контейнеров — не поломка (#7364), ядро 0.7.320 | прогон зелёный; 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков; погода в другом городе — живая, после одной заминки интернета (#7011); «всегда спрашивай» и «не переспрашивай» — голосом с колонки katana (Лоцман); «Поехать: холл?» и слова по дороге вслух на роботе ещё никто не слышал — это стенд `scripts/hil/talk` (#7368) и человек в мастерской |
| №35 | `trial/lyrical-8145443` — сборка 52114923178, выкатка 52121479099 (27.12, 14:17–14:23Z) | Химера начинает говорить через 0,08 с (#7374), робот предупреждает о севшей батарее вслух и в Telegram, заряд — по замеру (#7375), «Еду» на полторы секунды раньше, экскурсия не обрывается на развороте к людям (#7382), «продай три газеты» — счёт по словам людей (#7377), смотритель не считает крик зверя молчанием (#7378), ядро 0.7.324 | прогон зелёный; 4.1 — в первом прогоне один замер звена `odom` позади, повтор FAIL 0; 4.2 FAIL 0; 4.3 — только плата датчиков; вслух с колонки katana: «который сейчас час» — 2,5 с до первого звука, «выключи музыку» в тишине — 8,8 с: шесть секунд думала модель; под музыкой — стоп сразу, Химера — через 0,08 с (Камертон); «какой у тебя заряд?» — «Стою на зарядке, так что батарея полная»; само предупреждение о батарее вслух не слышали — для него батарея должна сесть; стенд разговора в пути (`scripts/hil/talk`, 17:11–17:42Z, все сцены): чтение таблички и подъезд к ней, вопросы на ходу, «одна поездка» со словами по дороге, «подожди» → «поехали», «всегда спрашивай» → «Поехать: столовая?» → «да», «стоп» — без отказов; «поезжай лучше сразу в холл» — 4 из 4; «не надо туда» — отказ стенда, а не робота: итог прошлой сцены сошёл за знак к реплике, поправлено |
| №36 | `trial/lyrical-ee3beb8` — не выкачен | — | собран и подготовлен 27.12, содержимое ушло в №37; остаётся ближайшим откатом |
| №37 | `trial/lyrical-de6411d` — сборка 52190021280, выкатка 52228184065 (28.12, 05:00–05:06Z) | первые слова раньше: пульс MiniMax держит соединение (#7407), повторы — с диска (#7398), прогноз дома под рукой (#7412), первое слово сказки — с первым звуком (#7411), «Еду» сразу (#7404); «Робот, выключайся» и выключение на севшей батарее (#7400, #7409); дела на потом — таймер, напоминание, поездка в срок (#7406, #7410); «забудь меня» и «забудь, что…» (#7402, #7408); «съезди в холл и вернись» (#7394); балалайка, гусли, баян (#7397); на тишину — один вызов облака вместо двух (#7390); ключ из чата не попадает в журнал (#7392); ядро 0.7.339 | прогон зелёный; 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков; вслух с колонки Dell, 12 фраз: от принятой фразы до первых слов — 0,8 с, когда отвечает код (было 1,25), и 2,0 с при одном вызове модели (было 4,0); «выключайся» → «нет» → «Хорошо, остаюсь»; просьба погасить дошла до трёх плат за 2–6 с, юниты на это время сняли, по-настоящему не гасили (Кульман); отложенная поездка на проводе не началась; «забудь меня» стёрло имя и голос, сказка и балалайка — чисто (Камертон). Нашли: таймер говорил «Время вышло: минуту», короткое «да, забудь» робот не принимал — обе правки в ядре после 0.7.345. Стенд разговора в пути (07:55–08:53Z, все восемь сцен, 29 проверок) — без отказов; чтение таблички прошло со второго раза |
| №38 | `trial/lyrical-f66a3aa` — сборка 52272221258, выкатка 52276852851 (28.12, 10:34–10:40Z) | мозг — DeepSeek V4.1 Flash из подписки MiniMax: счёт DeepSeek опустел в 08:45Z (#7445); дела на потом по событию — «когда закончится песня», «когда увидишь кошку», «когда все уйдут», «когда я скажу „вечеринка“» (#7444, ядро 0.7.346–0.7.350); «да» и «нет» на вопрос робота — без паузы (#7427); голос `speech-2.8-hd` (#7431); режим «отвечай звуками» (#7433); сторож денег (#7443); своё ухо в тени (#7419); ядро 0.7.351 | прогон зелёный; 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков; вслух с колонки Dell, около тридцати фраз (Стапель, Камертон, Лоцман): счёт, погода, сказка, звери, рэп, «вечеринка», анекдот после песни, снимок, музыка выключилась через десять минут после ухода людей; «нет, не надо» — ответ через 1,35 с после слов (было 2,84). Нашли: через MiniMax модель отвечает словами вместо команды — переспрос +1,5 с (№39); одиночное «нет» ждёт три секунды (№39); «что-нибудь спокойное» играет клуб (№39); под музыку «когда все уйдут, выключи музыку» гасит её сразу (№40) |
| №39 | `trial/lyrical-7fa5aeb` — сборка 52287458913, выкатка 52290541808 (28.12, 12:01–12:06Z) | команда с первого раза и поиск в интернете через MiniMax (#7449, ядро 0.7.352–0.7.355); короткие «да», «нет», «стой» (#7447); спокойная музыка из кэша (#7448); «подъедь к Степанычу» (#7446) | прогон зелёный; 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков; вслух с колонки Dell, 7 фраз: от принятой фразы до первых слов счёт — 2,7 с (на №38 5,1), погода — 2,5 с (4,6), «Нет.» — ответ через 1,3 с после слова, переспросов ни одного; «кто чемпион мира по шахматам» — нашёл через MiniMax. Нашли: к спокойной музыке робот прибавил «лоуфай синтезом у меня не выходит» (№40) |
| №40 | `trial/lyrical-22100b6` — сборка 52300507417, выкатка 52311667824 (28.12, 14:08–14:21Z) | «передай Маше, что ужин готов» — при встрече, «когда все уйдут, выключи музыку» не гасит её сразу (#7454, #7455, ядро 0.7.356); «включи весёлую музыку» — сочинённое раньше под настроение (#7451); спокойная музыка без «лоуфай синтезом у меня не выходит» (#7452); занятый канал звука — не предупреждение (#7456); у проверок на раннерах GitHub есть срок (#7450) | прогон зелёный; 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков; вслух с колонки Dell: счёт — 3,1 с, погода — 3,5 с, весёлая музыка — игривая, спокойная — «Ставлю сочинённое раньше…», на «выключайся» спросил, «нет» — ответ через 0,1 с; пять фраз дел на потом прошли. Нашли: MiniMax, GitHub и поиск Google шли через туннель мастерской по 3–4 с на круг — пущены мимо туннеля (#7011, #7458) |
| №41 | `trial/lyrical-61242eb` — сборка 52340421543, выкатка 52344229589 (28.12, 17:09–17:15Z) | своё распознавание речи — GigaAM-v3 на Sound Pi рядом с Яндексом и вместо него, цепочка `yandex → gigaam → minimax → vosk` (#7460, #7463, #7419); видео владельца в Telegram не теряется молча (#7461); робот помнит разные виды лица (#7459); «Сейчас поищу.», пока ищет (#7457, ядро 0.7.359); «кого ты видишь?» смотрит заново, «разбуди меня» ставит будильник (#7462, ядро 0.7.362) | прогон зелёный; 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков; GigaAM готов через 4 с после старта узла, сравнение с Яндексом — 13 фраз, расхождение в одной, в журнале только числа; вслух: счёт — 2,7 с, погода — 2,9 с, «который час» — 0,8 с; «кого ты видишь?» и «а теперь?» — каждый раз новый запрос восприятия; будильник на 7:00 поставлен (3,7 с — модель ответила со второго раза) и снят; «выключайся» — вопрос, «нет» — «Хорошо, остаюсь.» Нашли: ответ «такого дела нет» перечисляет вслух чужие отложенные сообщения вместе с текстом; «Отменил: завтра в семь утра разбужу вас.» звучит как обещание Стенд разговора в пути (19:07–19:31Z, все восемь сцен, 29 проверок) — без отказов, все с первой попытки |
| №42 | `trial/lyrical-d8ba27d` — сборка 52361682311, не выкачен | — | собран и подготовлен 28.12 вечером (ядро 0.7.363–0.7.364); содержимое ушло в №45 |
| №43 | `trial/lyrical-960c42a` — сборка 52380558057, не выкачен | — | собран 28.12 ночью (#7468); содержимое ушло в №45 |
| №44 | `trial/lyrical-fc1d0e9` — сборка 52392048677, не выкачен | — | собран 28.12 ночью (ядро 0.7.368, карта в чате #7469–#7471); содержимое ушло в №45, остаётся запасным |
| №45 | `trial/lyrical-fa9c0d0` — сборка 52402737627, выкатка 52453149078 (29.12, 05:01–05:06Z) | слова модели рядом со стопом музыки, сетом, делом на потом — без второго вызова модели (ядро 0.7.364); «такого нет» не зачитывает чужие сообщения, манера с одним знакомым на весь разговор (0.7.363); «разбуди меня» — будильник, «отмени будильник» — только он (0.7.365–0.7.366); карта и точки маршрута в чате, «где ты на карте?» (#7469–#7471, ядро 0.7.367–0.7.368); DeepSeek молчит 10 с — отвечает MiniMax (0.7.369); имя знакомого от своего распознавания, когда Яндекс слышит другое слово (#7468) | 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков; GigaAM готов через 4 с после старта узла; вслух с колонки Dell: счёт — 2,3 с; «выключи музыку» — кодом за 0,2 с; «разбуди меня в семь утра» — фраза модели отброшена без второго вызова, 2,06 с (на №41 3,7 с), будильник снят; «отмени чайник» — «Такого у меня нет. Есть: когда увижу … — передать слова.» без текста; вопрос о знакомом — Яндекс и своё распознавание совпали, ожидания не было; «выключайся» → «нет» → «Хорошо, остаюсь.» Нашли: на «выключайся» модель сама спросила «Выключиться совсем?» — повтор +1,4 с (ядро 0.7.371) |
| №46 | `trial/lyrical-cbf199b` — сборка 52459265548 (упавшая часть перезапущена: в 06:10Z сборщик 133 с не мог соединиться с github.com, качая ядро), выкатка 52465422745 (29.12, 06:34–06:39Z) | «Выключиться совсем?» модели рядом с выключением — без второго вызова, вопрос задаёт код (ядро 0.7.371); «Отменил: будильник завтра в семь утра.» (0.7.370); карта в чате крупнее (#7478); пакеты голоса — openai 3.76.1, openai-agents 0.30.0 (#7472) | 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков; вслух с колонки Dell: счёт — 2,2 с; «выключайся» — вопрос через 1,9 с, «нет» — «Хорошо, остаюсь.» через 8 мс; «разбуди меня в семь утра» → «Напомню завтра в семь утра: пора вставать.», «отмени будильник» → «Отменил: будильник завтра в семь утра.» Нашли: pyyaml в образе голоса — 6.0.3, бамп dependabot до образа не доходит (#7481) |
| №47 | `trial/lyrical-aef53a2` — сборка 52471271911, выкатка 52475845569 (29.12, 07:48–07:54Z) | образ голоса ставит пакеты не ниже своего requirements.txt: pyyaml 6.0.5 (CVE-2026-142207), aiohttp 3.14.5, coverage 7.18 (#7483, тест `test_voice_image_requirements_floors.py`) | 4.1 и 4.2 FAIL 0; 4.3 — только плата датчиков; в контейнере голоса PyYAML 6.0.5 с C-парсером, aiohttp 3.14.5, coverage 7.18.1, resemblyzer 0.1.4; опознание голоса и своё распознавание поднялись, исключений за 10 мин нет; вслух: счёт — 3,4 с. Колонка стенда второй раз «съела» начало синтезированной фразы («а вот сколько…») — повтор прошёл |

## 8. После испытания

- Опись к уборке ветки — `docs/research/2026-12-20-lyrical-cleanup-inventory.md`; удаления идут отдельными PR, каждый
  хозяин своё, после того как робот отъездил на Lyrical.
- Кандидаты «своё заменить штатным из Nav2 1.5» (каждый — после своей проверки на стенде): штатный узел дерева `Spin`
  с `is_recovery="false"` вместо своего `TurnSpin` — **исполнено** #6845 (сим 20.12 и 21.12 — развороты те же, стенд
  №7 — развороты 4/4, тупик 6/6);
  чекер цели с `xy_goal_tolerance_buffer` вместо компромисса `stateful: false` (в симуляторе разницы нет — решает
  стенд разворотов); штатная отмена «сироты» в `BtActionNode::halt()` вместо обхода в тулах (#4435); признак «упёрся»
  своим плагином `nav2_core::ProgressChecker` вместо патча сервера.
