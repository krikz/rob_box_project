# Ролик из HIL: РОББОКС едет в Gazebo

Как снять ролик (MP4 и GIF ≤ 2 МБ), где стек настоящего робота (Nav2, rtabmap, защита) едет по данным
Gazebo на песочнице. Первый прогон 06.11.2026: мир Depot, картография с нуля. Что получилось и что нет,
записано в §9. Эпик HIL — #4371, стенд и подводные камни — `docs/research/2026-11-05-nav2-hil-tuning.md`.

Метки в тексте: **[измерено]** — на прогоне 06.11, **[код]** — по исходникам.

## 0. Что нужно и сколько это стоит

- Ключ в `authorized_keys` Main Pi, Vision Pi, Sound Pi и песочницы `10.1.1.250` (пароли нельзя).
- Замок стенда у координатора (`stand.lock`), деплой не идёт: `hil.sh on` ставит `/tmp/hil.lock` на Main Pi,
  и деплой на нём останавливается. Включать HIL только после сообщения «деплой готов».
- Время [измерено]: подготовка песочницы 5 мин (Depot 82 МБ), `hil.sh on` 2–3 мин, картография пяти целей
  ~8 мин стены, монтаж 2 мин.
- RTF [измерено 06.11.2026, устарело]: камеры 1280×720 по 10 Гц на программном рендере (EGL `dri2` не создавался,
  это llvmpipe) дали RTF **0.12**, цели не достигались за таймаут; камеры 960×540 и 480×270 по 3 Гц — RTF **0.7**.
  С видеокартой в контейнере (`HIL_SIM_DRI_CARD=/dev/dri/card1`, Intel UHD песочницы) рендер аппаратный, и стенд
  этажа с двумя камерами 1280×720 по 10 кадров в секунду держит RTF **1.000** [измерено 14.12.2026, §10]. Перед
  съёмкой проверь рендер: `docker exec rob-box-hil-gazebo grep GL_RENDERER /root/.ignition/rendering/ogre2.log`.
  В строке `llvmpipe` — камеры не поднимай.

## 1. Подготовка песочницы (один раз на ролик)

```bash
scripts/hil/video/sandbox_prep.sh        # из корня репо; копия частей репо в /home/ros2/rob_box_hilvideo
```

Что делает скрипт и на какие грабли наступили:

1. **Отдельная копия** `/home/ros2/rob_box_hilvideo`, а не `/home/ros2/rob_box_hil`: боевой чекаут песочницы
   лежит на старом коммите, миры в нём старые, и мы его не правим. Скрипт копирует `docker/sim`,
   `docker/main/{config,docker-compose.yaml}`, `docker/common`, `src/rob_box_sim/worlds`.
   `docker/sim/compose.yaml` делает `extends ../main/docker-compose.yaml`: без него `compose up` падает
   «open …/docker/main/docker-compose.yaml: no such file or directory».
2. **CRLF.** Файлы, собранные на Windows, приходят с `\r`. `ros_with_namespace.sh` падает
   `/bin/bash^M: bad interpreter`, контейнер gazebo выходит с кодом 127, `hil.sh on` пишет «gazebo не работает
   (exited 127)». Скрипт делает `sed -i 's/\r$//'` по `*.sh *.py *.yaml *.json5 *.sdf`.
3. **Depot из Fuel**: `https://fuel.gazebosim.org/1.0/OpenRobotics/models/Depot/6/Depot.zip`, 82 МБ, лицензия
   CC-BY 4.0 (автор Open Robotics) [измерено: API Fuel, `license_name`]. В репо не кладём, лежит в
   `fuel/Depot` на песочнице. Размер здания около 30×15 м, проходы между стеллажами 1.5–2.3 м.
4. **`trim_depot.py`** делает `Depot_vid`: без крыши, вентиляторов и окон (иначе сверху виден потолок), **без
   collision**. Последнее важно: в Depot есть только плоскость-пол в collision, стен и стеллажей для физики
   нет, робот физически проедет сквозь них. Лидар видит визуалы, Nav2 их объезжает, но столкновений с
   препятствиями физика не даст. Меши и текстуры — жёсткие ссылки (`cp -al`): симлинки на путь хоста внутри
   контейнера не видны («Unable to find file …/Depot.dae»).
5. **`patch_compose.py`** правит копию `compose.hil.yaml`: gazebo сначала строит мир `mkdepot.py` (шапка
   `polygon.sdf`, Depot, две камеры), потом запускает `hil_run.sh` со спавном в (0, 0).
6. **Карта = мир.** rtabmap кладёт начало кадра `map` в стартовую точку робота. Если спавнить робота не в
   (0, 0), цели в координатах мира уезжают на смещение (первая попытка 06.11: цель «в (−6, 4)» оказалась
   за стеной). Поэтому здание сдвинуто на `DEPOT_POSE=10.5 0 0` так, что спавн (0, 0) стоит на свободном
   полу, а цели считаются в тех же координатах.

Параметры мира и камер — переменные `DEPOT_POSE`, `DEPOT_TOP`, `DEPOT_CHASE`, `DEPOT_TOPW`, `DEPOT_CHW`,
`DEPOT_RATE` (см. `mkdepot.py`). Камеры: сверху над центром здания (центр кадра в мире `(10.5, 0)`, 40 пикс/м
после масштаба до 1280×720) и 3D-вид из угла здания.

## 2. Включение HIL

Только после «деплой готов» от координатора и с записью в `stand.lock` (`shidi hil-video <UTC>`):

```bash
export HIL_SANDBOX_REPO=/home/ros2/rob_box_hilvideo
export HIL_MAPS_DIR=/home/ros2/rob_box_hil/maps_depot_$(date +%H%M)   # СВЕЖИЙ каталог: карта пустая
scripts/hil/hil.sh on > /tmp/hil_on.log 2>&1; tail -5 /tmp/hil_on.log
scripts/hil/hil.sh status                    # в графе ровно один /controller_manager
```

- `hil.sh on` не стартует при существующем замке (`/tmp/hil.lock`); если прошлый `on` упал на песочнице, сначала
  `hil.sh off`, потом `on` снова.
- Каждому прогону новый `HIL_MAPS_DIR`: иначе rtabmap откроет старую базу и карта будет с хвостом. Боевую
  `./maps` и `/data` скрипт и так не примет.
- Реестр: `voice-assistant` на Sound Pi пересоздаётся с `WAYPOINT_DB_PATH=/data/hil/waypoints.db`, боевой
  `maps` до и после сверяется (`hil.sh off` пишет «боевой реестр карт … не изменился»).
- CAN только на чтение, параллельно со всей работой: `ssh ros2@10.1.1.10 'nohup timeout 3000 candump -t a -L can0
  > /tmp/can_video.log 2>&1 &'`. Остановить: `pkill -x candump` (не `-f`).

## 3. Картография и маршрут по точкам

```bash
ssh ros2@10.1.1.250 'cd /home/ros2/rob_box_hilvideo && (nohup ./runvideo.sh > out/runvideo.out 2>&1 < /dev/null &)'
# ждать конца: файл out/run_end.txt; прогресс:
ssh ros2@10.1.1.250 'grep -E "GOAL_END|RECOV|EM_ON|TIMEOUT" /home/ros2/rob_box_hilvideo/out/route.log'
```

`runvideo.sh` внутри контейнера `rob-box-hil-gazebo`: подписчики камер (`ign topic -e`, без ROS: сенсор
рендерит кадр только при подписчике), `rob_box_sim.map_recorder` (снимки `/rtabmap/map` и позы) и `route.py`.
`route.py` шлёт цели `NavigateToPose` по одной (цели M — картография по пустой карте, R — маршрут по карте)
и печатает `GOAL_START/GOAL_END` с sim time, номером кадра камеры, истинной позой, ошибкой до цели,
числом стопов защиты (эпизоды `/cmd_vel_emergency`) и восстановлений. Список целей — `GOALS` в начале `route.py`.

Камеры и RTF: `CAMERAS=1|0` (по умолчанию 1 у `runvideo.sh`, **0** у `runcoverage.sh`). Подписчики камер заставляют
сенсор рендерить, на программном рендере песочницы RTF падает до 0.33–0.34; без них RTF 1.0 [измерено 09.11].
Ролик пылесоса строится из TRACK-лога (`pose_anim.py`), кадры камер ему не нужны. При `CAMERAS=0` скрипт ещё
гасит подписчиков прошлого прогона. В контейнере процесс подписчика называется `ign-transport-topic`, а не
`ign topic`: гасить `pkill -f ign-transport-topic` (скрипты так и делают). `CAMERAS=1 ./runcoverage.sh` вернёт камеры.
Эта команда убивает и подписчика камеры съёмки (§10.4); launch поднимет его через секунду, но лучше гасить по теме:
`pkill -f 'ign-transport-topic .*/sim/video/video_'`.

Подводные камни:

- Код выхода `runvideo.sh` — код `route.py`. Нет `GOAL_START` в логе (ошибка, пустые цели, падение до первой цели) — строка `ERROR before GOAL_START` и ненулевой код: раньше пайп в `grep` отдавал 0. `ROUTE_LOG` (пусто — общий `out/route.log`) и `out/route.log` пишутся одним логом.
- `sandbox_prep.sh` не падает на файлах root в `out/` (контейнеры пишут туда от root): CRLF-шаг (`fix_crlf.sh`)
  обходит `out*` и `fuel`, и шаги 4–5 (Depot, `patch_compose.py`) выполняются.
- Остановить прогон: `docker exec rob-box-hil-gazebo pkill -f /route.py`. **Не** `pkill -f runvideo.sh` через
  ssh: шаблон совпадёт с самой ssh-командой и сессия оборвётся.
- «STATUS_SUCCEEDED» говорит про карту, а не про мир. Сверяй `err=` в `GOAL_END` (истинная поза против цели).
  Ошибка позы rtabmap/ICP видна в `maprec/poses.csv` (колонки `t,tx,ty,tyaw,ex,ey,eyaw`).

### 3a. Обход покрытием («пылесос», #4560) [код; на складе — две попытки 09.11, места разворота ещё не ездили]

После картографии (карта `/rtabmap/map` уже есть) вместо `runvideo.sh` — `runcoverage.sh`. Модули плана
и метрики берутся из `pylib/` копии (кладёт `sandbox_prep.sh`), а не из образа.

```bash
# сначала только план: out/coverage/plan.png, plan.json, строка PLAN и UNREACHABLE в out/coverage.log
ssh ros2@10.1.1.250 'cd /home/ros2/rob_box_hilvideo && ./runcoverage.sh --plan-only'
# обход (можно --max-poses 20 для пробы); конец — строка COVERAGE_DONE
ssh ros2@10.1.1.250 'cd /home/ros2/rob_box_hilvideo && (nohup ./runcoverage.sh > out/runcoverage.out 2>&1 < /dev/null &)'
ssh ros2@10.1.1.250 'grep -E "PLAN|UNREACHABLE|GOAL_END|EM_ON|COVERAGE_" /home/ros2/rob_box_hilvideo/out/coverage.log'
```

- Лог в формате `route.py` (TRACK, GOAL_START/GOAL_END, EM_ON/EM_OFF, RECOVERY). Полоса (start → промежуточные →
  end) уходит **одной целью `NavigateThroughPoses`** (`GOAL_START L0007_c3l2 target=[…]`, после `GOAL_END` —
  `LANE_FEEDBACK … remaining=`): робот не тормозит в каждой позе. Позами по одной (`--per-pose`) на попытке 3
  09.11 вышло 0.06 м/с и 59 % времени в движении. Пройденную точку убирает `RemovePassedGoals` в
  `docker/main/config/nav2/behavior_trees/navigate_through_poses.xml` (радиус 0.35 м); **без деплоя этого
  файла на Main Pi** (`L: Deploy and Verify`) Nav2 перепланирует через уже пройденные точки и возвращается к ним.
  Таймаут полосы — `--timeout` (45 с) на позу × поз + путь / 0.15 м/с (потолок `max_vel_x` Nav2).
  Неудачную цель исполнитель пропускает и считает; после `--max-fail` (5) неудач подряд останавливается,
  остаток — `NOT_SENT`.
- Итог `COVERAGE_DONE`: `coverage=` — доля **покрываемого** пола (до чего корпус дотягивается из достижимых
  центров) под корпусом по правде Gazebo; `coverage_free=` — доля **всего свободного** пола карты (с узкими
  местами и полосой у стен). Первая говорит, как исполнен план, вторая — сколько склада реально проехано.
  В строке `PLAN` то же для плана: `plan_coverage` и `plan_coverage_free`. Исходы целей — короткие имена
  (`SUCCEEDED`, `ABORTED`, `TIMEOUT`, `INTERRUPTED`…): `STATUS_*` из `route.run_goal` нормализует
  `GoalOutcome.from_route` (09.11 без этого 20 успехов засчитались неудачами). `goals=` — целей (полос),
  `poses=`/`poses_passed=` — поз плана в них и пройдено (успех — все, иначе по feedback Nav2).
  Движение по треку истинной позы: `moving_s`/`moving_pct` — время в движении (быстрее 0.03 м/с или 0.10 рад/с),
  `moved_m` — путь, `avg_mps` — путь / всё время обхода, `moving_mps` — путь / время в движении.
- **Остановить обход**: `docker exec rob-box-hil-gazebo pkill -INT -f 'python3 -u /coverage_run.py'` (или
  `-TERM`). Исполнитель отменяет текущую цель (`INTERRUPTED cancel` в логе, исход `INTERRUPTED`), шлёт нулевую
  скорость в `/cmd_vel` (`HALT`), остаток — `NOT_SENT`, и пишет `COVERAGE_DONE … stop=interrupted_SIGINT
  interrupted=yes` по пройденному. Второй сигнал — выход сразу, без итога.
- Пересчёт покрытия по логу без ROS: `python3 -m rob_box_sim.coverage_metric out/coverage/plan_map.npz
  out/coverage.log --out cov.png` (зелёное — покрыто, красное — пропущено, оранжевое — свободно, но корпусу
  недоступно: запас padding, узкие места, пол за проходом уже габарита).
- **Гифка прогона** (для Telegram, ≤ 2 МБ): `python3 -m rob_box_sim.coverage_anim out/coverage/plan_map.npz
  out/coverage.log run.gif --plan out/coverage/plan.json` (`--frames 60`, `--max-mb 2`, `--scale 1`; `.mp4` вместо
  `.gif` — через ffmpeg, если он есть). Зелёное — пол под корпусом по правде Gazebo, красное — ещё не покрыто,
  красные кружки — стопы защиты (`EM_ON`), синие точки — позы плана; в подписи покрыто м² / покрываемое — из
  `coverage_metric` (на последнем кадре совпадает с `covered_m2` в `COVERAGE_DONE`). Не влезает в лимит — кадры
  прореживаются, потом картинка сжимается.
- Ручки: `--spacing` (0.55 м), `--axis auto|x|y`, `--waypoint-step` (промежуточные позы на полосе, 0 — нет),
  `--timeout` на позу (45 с стены), `--per-pose`. Ось при `auto`: из планов, что накрывают не меньше 98 % лучшего,
  код берёт самый быстрый по оценке: путь / 0.15 м/с (`max_vel_x` Nav2) + 5 с на позу (5 с — догадка).
- **Места разворота** (`--turn-clearance`, умолч. 0.66 м = описанный радиус 0.43 + стоп защиты 0.20 + padding
  0.03). Полоса сбоку идёт по сужению 0.336 (у стеллажа корпус в 3 см), а концы полос, где робот крутится,
  стоят только там, где до занятого ≥ 0.66 м. Строку вдоль внешней стены и тупик уже 1.32 м план не берёт:
  развернуться там негде, задом план не выезжает. `--turn-clearance 0` — старый план (концы в 0.34 м от стены:
  попытка 1 на Depot 09.11, 58 стопов защиты за 10 мин). В симе центр вращения — задняя ось (−0.144 м),
  углам нужно 0.69 м: если у стен всё равно стопы — `--turn-clearance 0.69`. `--erosion 0.65` больше не нужен.
- **Поперечный проход** (по умолчанию; `--no-cross` — без него): полосы другой оси от места разворота до места
  разворота, только где они накрывают ≥ 0.25 м² пола, не накрытого основными полосами (торцы у колонн).
- **Проход по периметру** (#4607, `--perimeter` — после змейки, `--perimeter-only` — без змейки, для пробы)
  [код; в HIL не ездили]. Добирает полосу у стен, куда змейка с местами разворота не дотягивается.
  План — `rob_box_sim.coverage_perimeter`: середина полосы с концами в местах разворота плавно уводится к стене на
  `--wall-offset` (умолч. 0.4125 м = половина ширины 0.3025 + стоп защиты сбоку 0.08 + padding 0.03), концы остаются
  в местах разворота. Поэтому робот едет **только вперёд**: без разворота у стены и без заднего хода.
  Склон к стене — половина того, что пускает защита (`RAMP_GUARD_SHARE`, догадка до замера). У пилястр и колонн
  путь отходит заранее, чтобы препятствие не попало в коридор хода. Каждую позу пути план проверяет правилом защиты
  (`guard_stops`) и габаритом с padding; позу со стопом план не берёт и считает в `dropped_guard`.
  На каждый нырок уходят две цели: подъезд `P0003a` (`NavigateToPose` в место разворота) и сам путь `P0003f`
  (**`FollowPath`** контроллера Nav2: путь строит код, DWB едет по нему со своей проверкой по costmap). Если подъезд
  не удался, путь не шлётся (`NOT_SENT`), иначе DWB поехал бы к пути оттуда, где стоит.
  Строки лога: `PERIMETER_PLAN` (нырки, отброшенные, оценка прироста по плану), `PERIM_STRIP` на каждый нырок,
  `PERIMETER_DONE` (подъезды и пути, стопы защиты, `reverse_m` — сколько метров трека пройдено задом, покрытие по
  правде Gazebo до периметра и после). `COVERAGE_DONE` считает змейку и периметр вместе. Файл — `out/coverage/perimeter.json`.
  Ближе 0.38 м к стене вдоль неё ехать нельзя: при 0.336 защита даёт стоп (стена в коридоре хода, борт + 0.05 м).
  Пол в 0.03–0.11 м от стены периметр не берёт, это его предел.
  План без ROS: `python3 -m rob_box_sim.coverage_perimeter out/coverage/plan_map.npz --start X Y`.
- Строка `PLAN`: `turn_clearance`, `min_turn_clear_m` (самая тесная поза разворота до занятого — должна быть
  ≥ `turn_clearance`), `lanes_dropped_no_turn` (строки без места разворота), `clipped_m` (срезано с концов
  полос), `cross_lanes`.

### 3b. Первая ошибка PathCalc в M1 (#4682) [код; живой HIL ещё не прогонялся]

Это отдельное измерение глобального планирования, а не полный маршрут. Скорости, таймаут цели `route.py`,
speed zones и DWB critics не меняются. Нужен diagnostic NavFn 1.1.20
(`a097086719c88f781aa59788eca29ac6ca5e56db`) с failure-only binary snapshot и тем же gradient-origin patch,
который собирается в production-образ; diagnostic библиотека собирается отдельно. Snapshot patch и writer лежат
в `scripts/hil/diagnostics/`; весь Nav2 в репозиторий не копируется. Путь к ARM64-библиотеке передаётся явно;
baseline без `static_layer`.

```bash
# Один раз в свежем внешнем workspace на Main; каталог не должен существовать.
export PATHCALC_DIAG_WS=/home/ros2/rob_box_hil/nav2_diag_4682_snapshot
bash scripts/hil/diagnostics/build_nav2_pathcalc_snapshot.sh

# Только после выделения HIL-окна координатором. Сценарий сам делает on/off для каждой попытки.
export PATHCALC_OUT="$PWD/.tmp/depot-route-4682/pathcalc_$(date -u +%Y%m%dT%H%M%SZ)"
export PATHCALC_DIAG_LIB="$PATHCALC_DIAG_WS/install/nav2_navfn_planner/lib/libnav2_navfn_planner.so"
bash scripts/hil/diagnostics/run_depot_pathcalc.sh
```

Сценарий делает **не более трёх** свежих M1. Перед каждой целью `ros2 lifecycle get` должен вернуть
`active [3]` для `bt_navigator`, `planner_server`, `controller_server` и `smoother_server`; иначе M1 и bag не
запускаются, сохраняются lifecycle/service raw, вердикт `LIFECYCLE_NOT_ACTIVE`, выход 33. Это отдельный
startup/lifecycle класс. При повторном lifecycle abort сначала проверить доступность `change_state`; перезапускать
можно только lifecycle manager, не отправляя цель неактивной ноде и не смешивая этот сбой с PathCalc.

На первом `Failed to create a plan from potential` сценарий останавливает `route.py`, затем до cleanup забирает
`pathcalc_snapshot.bin`: versioned little-endian scalar header, внутренние `costarr/potarr` и полные `pathx/pathy`.
Producer пишет только на исчерпании `calcPath`, через `.tmp` и atomic rename до следующего `setNavArr`; успешный путь
файла не создаёт. В пределах попытки действует first-write-wins, stale final удаляется перед следующей M1. Runner
требует успешный remote rc и проверяет magic/version/точную длину по `nx/ny/npath`; отсутствующий или повреждённый
snapshot — `PATHCALC_SNAPSHOT_CAPTURE_FAILED`, выход 41. Затем сохраняются Nav2 raw, `calcPath_error.log`,
`/evaluation` и остальной bag, а также `get_costmap_error.log` с UTC/ROS timestamps запроса и ответа. Маршрут не
продолжается. `EVIDENCE_CAPTURED` (выход 0) означает только полученную диагностику, не route PASS. Если ошибки нет в
трёх попытках — `EVIDENCE_INSUFFICIENT recurrences=0/3`, выход 4; это не PASS и не доказательство исправления.
Ошибка снятия costmap — выход 40, тоже не evidence PASS.

Каждая попытка и любой выход после `on` проходят финальный gate: `hil.sh off`, отсутствие `/tmp/hil.lock` и
Gazebo, удаление временного compose/start overlay, `NAV2_PARAMS_OVERLAYS` и `USE_SIM_TIME=true` отсутствуют в
production `nav2`, а `hil_off.log` подтверждает неизменный боевой `SELECT * FROM maps`. Нарушение даёт
`CLEANUP_FAILED`, выход 50, даже если PathCalc пойман. Существующий чужой lock до `on` — выход 20 без `pkill`,
`off` или отправки цели. Артефакты каждой попытки лежат в `$PATHCALC_OUT/<run_id>_rN/`, общий вердикт — в
`$PATHCALC_OUT/verdict.log`.

R5 сюда не входит: финальный yaw разбирается отдельно по последним 20 с `/cmd_vel` и `Oscillation` scores, без
смешивания с global-planning классом M1/M4/R3/R4.

### 3c. Такт принятия M1 контроллером Nav2 (#4682)

Для повтора с отсоединённым входом yaw можно записать оба аргумента фактического вызова
`goal_checker` при успехе. Патч добавляет журнал в `controller_server` и сохраняет результат
проверки позы. Дедлайн M1 остаётся 200 с симуляции.

```bash
# На хосте с тем же образом и архитектурой, что у Nav2 на Main. Заполнить новый внешний каталог.
M1_GOAL_PROBE_IMAGE="$(docker inspect -f '{{.Image}}' nav2)" \
M1_GOAL_PROBE_DIR="$HOME/rob_box_hil/m1-goal-probe" bash scripts/hil/diagnostics/build_nav2_goal_check.sh

# На хосте запуска HIL нужны libcontroller_server_core.so, nav2_image_id и probe.sha256.
# Запускаем только в согласованное HIL-окно.
export M1_REPEAT_OUT="$HOME/rob_box_hil/m1-$(date -u +%Y%m%dT%H%M%SZ)"
M1_GOAL_PROBE_DIR="$HOME/rob_box_hil/m1-goal-probe" M1_YAWATGOAL_ISOLATE=1 \
M1_REPEAT_SHORT_CIRCUIT=false M1_REPEAT_TRANS_STOPPED=0.03 \
    bash scripts/hil/repeat/run_m1_repeat.sh

# В окружении ROS 2 (Lyrical) с сообщениями, после off. /run содержит артефакты попытки.
docker run --rm --network none --entrypoint /bin/bash \
    -v "$M1_REPEAT_OUT:/run:ro" -v "$PWD/scripts/hil/diagnostics:/diag:ro" rob_box_sim:hil \
    -c 'source /opt/ros/lyrical/setup.bash && python3 /diag/compare_goal_check.py /run' \
    >"$M1_REPEAT_OUT/goal_check_comparison.json"
```

До цели runner проверяет активный `controller_server`, образ, SHA библиотеки внутри контейнера,
маркер активации и граф `/cmd_vel_yaw`. Библиотека монтируется только в HIL под своим замком.
`goal_check_reached.log` содержит входные позы, TF-кадры, их метки и скорости. `params_values.txt`
хранит живые допуски и `stateful`. Если контроллер нигде не принял цель, runner пишет
`GOAL_CHECK_TRACE_NO_REACH`, а исход маршрута берётся из `route.log`.

Разбор сопоставляет GT по заголовкам симуляции с двумя моментами, тактом решения и меткой
позы, которую получил Nav2. Пустой отсчёт означает, что среди записей в пределах ±4 с по
времени получения нет метки симуляции ближе 100 мс. Ошибка GT считается до исходной цели в
`route.log`. Команды привода показываются по времени получения в bag.

`--goal NAME` (по умолчанию `M1`) читает `GOAL_START`/`GOAL_END` любой цели маршрута.
К старым полям добавляются `goal_end_sim`, `goal_end_result`, `goal_end_err`,
`goal_end_wall_ns` и GT через 0.5 и 1.5 с после `GOAL_END` (`gt_500ms_after_goal_end`,
`gt_1500ms_after_goal_end`). Wall `GOAL_END` — метка решения плюс разница sim; sim в
`route.log` квантован по 10 мс (`goal_end_wall_precision_ms`). Нет строки `GOAL_END` —
эти поля null, без падения. Окно GT в мешке: wall−4 с .. wall решения +6 с. Команды
привода по-прежнему −0.3..+0.6 с.

## 4. Запись видов

Камеры пишут PNG сами (`<save enabled="true">`) в `out/frames/video_top` и `video_chase`, по sim time.
Номер кадра ↔ sim time `compose.py` берёт из линейной подгонки по `GOAL_START/GOAL_END`.

## 4а. Звук робота (#5775) [измерено на стенде 14.12.2026]

Видео из Gazebo немое, а речь робота в HIL звучит из его настоящих колонок. Записать её можно без микрофона: ReSpeaker
отдаёт в захвате шестым каналом «merged playback» — то, что ушло в динамик (речь, звуки, музыка одной дорожкой, 16 кГц).
`audio_node` пишет этот канал в WAV, пока в каталоге лежит файл-флажок. Каталог `/data` контейнера `voice-assistant` —
это `docker/sound/data/voice` на Sound Pi; он принадлежит root, поэтому флажок ставится изнутри контейнера.

```bash
B="docker exec voice-assistant sh -c"
ssh ros2@10.1.1.22 "$B 'mkdir -p /data/playback_tap && echo take1 > /data/playback_tap/arm'"   # запись началась
# … заезд … (журнал audio_node: «[playback-tap] запись начата: /data/playback_tap/take1_<время UTC>.wav»)
ssh ros2@10.1.1.22 "$B 'rm /data/playback_tap/arm; sleep 2; ls -la /data/playback_tap'"         # .wav и .json
scp "ros2@10.1.1.22:rob_box_project/docker/sound/data/voice/playback_tap/take1_*" .
ssh ros2@10.1.1.22 "$B 'rm -rf /data/playback_tap'"                                             # убрать за собой
```

В `.json` — `started_unix`: когда прозвучал первый отсчёт (часы Sound Pi). По нему дорожка ставится под видео. Замер
14.12: восемь минут записи, потерянных кусков 0; в паузах в файле точные нули (микрофоны в него не попадают), начала
шести реплик совпали со строками `SpeechEvent started` журнала `tts_node` с точностью шага замера 0,1 с. Запись длиннее
30 минут закрывается сама и снимает флажок. Музыку и звуки `scsynth` в этом канале ещё не слушали.

## 5. Монтаж и экспорт

Скилл `vizavi-motion` (раскадровка, подписи, ритм, проверка экспорта) для оформления, а материал только
настоящие кадры прогона. Сборка — `make_video.py`: титульная карточка, основной отрезок (вид сверху с
растущей картой rtabmap, истинной позой, следом, 3D-камера в углу, плашка «sim время, ускорение, фаза, цель»),
итоговая карточка с честной сводкой по целям из `route.log`, затем MP4 и GIF.

```bash
ssh ros2@10.1.1.250 'docker run --rm --entrypoint python3 \
  -v /home/ros2/rob_box_hilvideo/out:/run:ro -v /home/ros2/rob_box_hilvideo:/s:ro -v /tmp/vid:/o \
  rob_box_sim:hil /s/make_video.py /run /o <T0_sim> <T1_sim> --gif-mb 2'
scp ros2@10.1.1.250:/tmp/vid/hil_depot.mp4 ros2@10.1.1.250:/tmp/vid/hil_depot.gif .
```

`T0..T1` — sim время удачного отрезка (из `GOAL_START` первой цели до `GOAL_END` последней хорошей).
Выходы [измерено]: MP4 1280×720, 20 к/с, H.264, yuv420p, без звука, 2.5 МБ, 55 с (ускорение ×5);
GIF 640 px, 10 к/с, ×8, 1.2 МБ — `make_video.py` понижает ширину, кадры и палитру, пока GIF не влезет в предел.
Проверка экспорта: `ffprobe` (кодек, размер, `pix_fmt`, число кадров) и просмотр кадров начала, середины, конца.

## 6. Выключение и проверки «после»

```bash
scripts/hil/hil.sh off                      # сим гаснет первым; реестр карт сверяется со снапшотом
scripts/hil/hil.sh status                   # замка нет, на Main работают ros2-control и lslidar
# md5 боевых конфигов nav2 совпали с замером «до»
ssh ros2@10.1.1.10 'cd /home/ros2/rob_box_project/docker/main/config/nav2 && md5sum *.yaml'
ssh ros2@10.1.1.10 'docker inspect nav2 --format "{{range .Config.Env}}{{println .}}{{end}}" | grep -c NAV2_PARAMS_OVERLAYS'  # 0
# CAN: только статус-кадры VESC (команды 9, 14, 15, 16, 27), команд 0..8 нет
ssh ros2@10.1.1.10 "python3 - /tmp/can_video.log" <<'EOF'
import sys, collections
c = collections.Counter()
for l in open(sys.argv[1]):
    p = l.split()
    if len(p) > 2:
        try: c[(int(p[2].split('#')[0], 16) >> 8) & 0xFF] += 1
        except ValueError: pass
print(dict(sorted(c.items())))
EOF
rm "$STAND_LOCK"                            # замок стенда; написать координатору «стенд свободен»
```

Каталоги `HIL_MAPS_DIR` на Main Pi (`/home/ros2/rob_box_hil/maps_depot*`) остаются: это не боевые карты.
Каталог `out/` на песочнице принадлежит root (кадры пишет контейнер): чистить только контейнером —
`docker run --rm --entrypoint bash -v …/out:/o rob_box_sim:hil -c 'rm -rf /o/*; chmod 777 /o'`.

## 7. Подсказки по миру

- Мир Depot: на кадре сверху большое свободное место на западе, стеллажи и ящики на востоке, коридор между
  рядами ящиков и стеллажей шириной около 1.7 м. Колонны здания в 3D-виде заслоняют обзор.
- Другие миры Fuel: AWS RoboMaker Small House, офис, больница (лицензии проверять на карточке модели в Fuel;
  Apache-2.0 и CC-BY подходят). Не проверялись.
- Большое здание — свой мир `building` (#4468, `rob_box_sim.building_floor`): этаж 58 × 15 м, 20 кабинетов,
  стены с collision, в репо. Готовые миры разобраны в PR шага 1 карточки #4468. Запуск — `HIL_SIM_WORLD=building`
  (обычный `compose.hil.yaml`, без Depot), точки-кабинеты — `ROUTE_GOALS_FILE=/sim_worlds/building.goals.yaml
  ./runvideo.sh aud_101 dean …` (имена из файла, порядок — как в аргументах). В Gazebo ещё не запускался [код].
  План с точками: `docs/runbooks/img/hil-building-plan.png` (коробки, прочитанные из `building.sdf`).
  Полный прогон (карта, маршрут, локализация) одной командой — `docs/runbooks/hil-building.md`.

## 8. Чего не делать

- Не включать HIL до «деплой готов». Не оставлять HIL включённым: деплой остановится на замке.
- Не писать боевые карты: `HIL_MAPS_DIR` свежий, не `./maps` и не `/data`.
- Не называть цель достигнутой по `STATUS_SUCCEEDED`, не сверив с истинной позой.

## 9. Что вышло 06.11.2026 [измерено]

Мир Depot, спавн (0, 0), здание сдвинуто на +10.5 по X. Логи прогонов — в каталоге оператора
(`scratchpad/hilvideo/run1_route.log`, `run2_route.log`).

| прогон | цели | итог |
|---|---|---|
| 1 | M1–M5 (картография) | все 5 достигнуты, ошибка 0.19–0.28 м, стопов 0, 1 восстановление; ошибка позы rtabmap до 0.33 м |
| 1 | R1 | Nav2: «дошёл» за 65 с, но истинная поза в 6.4 м от цели, 4 стопа защиты; ICP-оценка ушла (на t≈270 с ошибка 4.6 м, к 430 с 12.7 м) |
| 2 | M1, M2 | дошли, ошибка 0.19 и 0.23 м |
| 2 | M3–M5, R1 | «дошёл» по карте, истинная ошибка 3.6–11.4 м: оценка позы ушла между M2 и M3 (sim 112–148 с), 3 стопа и 6 восстановлений на R1 |

Вывод: картография в Depot работает, пока ICP-одометрия держится, но надёжного возврата по готовой карте
**нет**: оценка позы уходит на метры в зале с редкими опорными поверхностями. Причина ICP-ухода не
исследована [догадка: большой открытый зал, лидар видит мало геометрии]. Маршрут по готовой карте в
ролик не вошёл. Первый запуск на 1280×720/10 Гц (RTF 0.12) и вторая попытка с неверным смещением карты в
счёт полных прогонов не вошли: цели в них не выполнялись.

Причина найдена позже (#4495, разбор — `docs/research/2026-11-05-nav2-hil-tuning.md` §9) [измерено]:
ICP-одометрия теряется на быстром развороте и без `Odom/ResetCountdown` не возвращается до конца прогона.
С `Odom/ResetCountdown=1` у `icp_odometry` 12 целей Depot дали ошибку 0.17–0.34 м.

## 10. Съёмочная площадка этажа: манекены и камеры (#5773)

Для ролика, где робот ездит по кабинетам, а в кабинетах «люди». Главный кадр — мостик шлема с экраном передней
камеры робота; второй план — камера за роботом. Всё ниже — мир `building`, стенд этажа (`docs/runbooks/hil-building.md`).

### 10.1 Мир с людьми

```bash
PYTHONPATH=src/rob_box_sim python3 -m rob_box_sim.stage_people --world src/rob_box_sim/worlds/building.sdf \
    --out src/rob_box_sim/worlds/local/building_people.sdf --list people.json
```

- Мир с манекенами — **копия** в `worlds/local/` (не в git). Исходный `building.sdf`, карты стенда и `route12` не
  меняются. Имя мира внутри файла остаётся `building`: сервисы `/world/building/…` и точки `building.goals.yaml` те же.
- Команда записывает рядом с SDF каталог `people/` (OBJ, MTL и PNG). Переноси его **вместе с миром**.
  Исходные текстуры вымышленных взрослых и одежды созданы для сцены в ImageGen и лежат в `worlds/people/`.
  Поля `portrait` и `look` в JSON закреплены за именем модели в `CAST` и сохраняются при смене позы.
- На этаже 41 человек, трое из них в холле. В обычной расстановке 13 сидят. Места заданы в
  `rob_box_sim/stage_people.py` (`ROOM_SPOTS`, `HALL_SPOTS`). Плохое место команда не пропустит: манекен в мебели или
  стене, на точке кабинета, на пути от двери к точке (в кабинете с двумя дверями — от обеих), в коридоре.
- Лидар видел исходные модели из примитивов [измерено 14.12.2026]. Из (0; 0) на стоящего в 2,3 м
  лучи 36–37° и 40–42° дают 2,31–2,36 м
  (две ноги), между ними стена в 5,2 м. Карту стенда, снятую без манекенов, локализация держит: ошибка позы по
  приезде в три точки 4,2–4,6 см.
- Каталог копируется на песочницу шагом `run_building.sh prep` вместе с остальными мирами: команду выше запускай в
  том чекауте, из которого идёт `prep`.

#### Перемена в 101 и 102 (#6143)

Сначала собери образ с плагином Fortress. Старый образ выдаст `Failed to load system plugin [librob_box_recess.so]`
и оставит студентов на месте. Из корня репозитория на машине симуляции выполни

```bash
docker build -f docker/sim/Dockerfile -t rob_box_sim:local .
PYTHONPATH=src/rob_box_sim python3 -m rob_box_sim.stage_people --recess --interior \
  --world src/rob_box_sim/worlds/building.sdf --out src/rob_box_sim/worlds/local/building_recess.sdf
SIM_WORLD=local/building_recess SIM_CAMERA=true docker compose -f docker/sim/compose.yaml up -d gazebo robot-state-publisher
docker compose -f docker/sim/compose.yaml logs -f gazebo | grep --line-buffered -F '[recess]'
```

Как и для обычного этажа, подставь свою `SIM_DRI_CARD` при необходимости. При общем запуске по § 10.3
укажи `HIL_SIM_WORLD=local/building_recess`. Для потолочной камеры сгенерируй мир с `--recess --ceiling-tags`
и перенеси также `building_recess.tags.json`. Для возврата к неподвижной сцене выбери прежний мир.
Файлы из `worlds/local` переносим вместе с каталогами ресурсов. Плагин устанавливается при сборке пакета
`rob_box_sim`, путь задаёт окружение рабочего пространства.

Пять студентов уже стоят перед партами. Через 3–4,1 с после появления модели `rob_box` выходят по очереди.
Трое идут в столовую, двое в библиотеку. Каждый проводит 40 с на месте, возвращается в свою аудиторию
и через 20 с выходит снова. Пауза Gazebo останавливает и расписание. Начальная расстановка записывается
в `--list`, фактические остановки — в журнал `[recess]` (время с появления робота, имя и поза в мире).

В том же режиме остальные 36 человек двигаются на своих местах. В обычной рассадке 27 человек
переносят вес с ноги на ногу, шесть работают за клавиатурой с паузами, двое подносят ложку ко рту.
Каждый поворачивает и наклоняет голову в своём темпе. Текстуры лиц сохраняются, мимика не меняется.
Сантехник в санузле орудует ключом, оглядывается, с 8-й по 19-ю секунду приседает, делает две затяжки
и встаёт. Цикл повторяется каждые 42 с симуляции. Для съёмки лица без руки в кадре пропусти 10–17-ю секунды.
Поза головы, рук и инструмента меняет изображение камеры. Габариты неподвижных людей для планировщика
и коллизии основания остаются прежними. Поведение по ролям задаёт
`src/rob_box_sim/rob_box_sim/stage_activity.py`, длительность движений — `src/rob_box_sim/src/activity.hpp`.

Цели и задержки меняются в `rob_box_sim/recess.py` (`TRIPS`). На сетке западного крыла с шагом 10 см студенты
перестраивают путь с учётом мебели, остальных людей и габарита движущегося робота. У 101 две двери, у
библиотеки одна. При перекрытом проходе студент ждёт или выбирает другой доступный путь. Робот видит
их камерой и GPU-лидаром. Система симуляции не командует колёсами. При телепортации робота или
наезде в тесном проходе исключить контакт нельзя. Обычный `route12` проверяй на штатном мире.

#### Гости для гида (#6270)

Флаг `--guests` (включает `--recess`) добавляет двух гостей: «рыжая в кардигане» и «рыжебородый в клетчатой», лица из
свободных ячеек `people/faces.png` — у жителей этажа таких нет. Сетка гостей — весь этаж с тамбуром.

```bash
PYTHONPATH=src/rob_box_sim python3 -m rob_box_sim.stage_people --guests --new-year --ceiling-tags \
  --world src/rob_box_sim/worlds/building.sdf \
  --out src/rob_box_sim/worlds/local/new_year_guests/building_new_year_guests.sdf
```

Образ сима нужен с плагином гостей (`src/rob_box_sim/src/recess.*` с develop после #6274/#6276). Для стенда HIL
`HIL_SIM_WORLD=local/new_year_guests/building_new_year_guests` и свой `HIL_SIM_IMAGE` (на katana — `rob_box_sim:hil-guests-*`).

- Через 20 и 21 с после появления `rob_box` гости входят из тамбура и встают ждать в холле сбоку от входа, в 4,8 и
  5,4 м от старта стенда, лицом к роботу.
- Пойдут, когда робот подъедет к ним ближе 4 м, а потом отъедет на 0,4 м. Идут по его следу в 1,6 и 2,4 м: с 1,6 м
  развернувшийся робот видит лицо. Место на следу считается от встречи: пока робот не отъехал на 1,6/2,4 м, гость
  стоит и смотрит на него. Раньше после разворота у гостей место попадало на дорогу подъезда, впереди робота, и
  гость шёл наперерез: 0,74 м до робота, поездка до аудитории 101 — 156 с вместо 86 (#6289).
- Разворот на месте плагин ездой не считает. Начало модели робота впереди оси колёс на 0,1435 м, и при развороте
  оно едет вбок: 180° — 0,29 м по правде Gazebo. Ездой считается только движение вдоль курса.
- Робота, едущего на них (развернулся у точки и выезжает), пропускают — отходят с его полосы вправо по ходу робота.
- Пока робот стоит у точки кабинета, гость, чьё место на следу пришлось на дверной проём или в 0,8 м от него, встаёт
  рядом вне проёма, в 1,6 м и дальше, в поле камеры: Nav2 не строит путь сквозь человека в двери.
- Робот простоял у них 3 мин — экскурсия кончилась, гости остаются.

Команды — тема Gazebo `/rob_box/guests`, всем гостям или одному по имени:

```bash
docker exec rob-box-hil-gazebo ign topic -t /rob_box/guests -m ignition.msgs.StringMsg -p 'data: "reset"'
docker exec rob-box-hil-gazebo ign topic -t /rob_box/guests -m ignition.msgs.StringMsg -p 'data: "stay person_guest_2"'
```

`reset` — снова в тамбур, войдут через свою задержку; `enter` — войти сейчас; `wait` — снова ждать робота там, где
стоят; `follow` — идти за роботом; `stay` — остаться (отставший). Переходы и команды — в журнале `[recess]`
(`person_guest_1 waiting -> following …`). Правила движения — `src/rob_box_sim/src/recess.hpp` (`visit`, `gather`),
проверка — `tests/unit/sim/guests.cpp`.

Тул гида `face_group` (поворот к группе, что шла следом) и другие тулы можно вызвать в обход модели подписанным
запросом `/mcp/execute` (sender `harness`) из `voice-assistant` на Sound Pi:

```bash
params=$(printf '%s' '{"turn": false}' | base64 -w0)
docker exec -i voice-assistant bash -lc \
  "source /opt/ros/lyrical/setup.bash; source /ws/install/setup.bash; python3 - face_group $params 40" \
  < scripts/music/live_check_mcp_call.py
```

Ответ — одна строка JSON исхода: `people`, `people_deg`, `people_m`, `group`, `group_deg`, `trail_deg`. Направления
сверяй с журналом `[recess]` (где встали гости) и правдой `/sim/ground_truth/odom`.

### 10.2 Что видит камера робота

Передняя камера стоит на высоте 0,57 м и смотрит вверх на 15° (#5790). Половина кадра по высоте — 19,7°.
По центру кадра макушка человека ростом 1,72 м помещается по высоте примерно с 1,7 м от камеры.
При прежней горизонтальной установке требовалось 3,4 м [кадр сима 14.12.2026].

- Первый манекен кабинета — **собеседник**. Обычно он стоит в 3,5–4 м прямо по курсу точки кабинета.
  Код (`camera_blind_to`, `view_problems`) требует его в кадре при любой остановке робота в допуске цели Nav2, включая
  двойной недоезд: точки реестра стенда записаны на 0,24 м ближе к двери, чем точки этажа, и до них робот снова не
  доезжает на допуск (стенд: встал в y 2,14 при точке этажа 2,60).
- У лестницы за точкой сразу марш, собеседника в кадре нет (`ROOMS_WITHOUT_VIEW`).
- В санузле перед кабинками стоит сантехник с гаечным ключом. Он смотрит на вход и остаётся стоять
  в режиме `--close-up` без перемены. В исходной позе кепка и ключ входят в габарит манекена. Его текстура лежит в `people/plumber.png`.
- При разрешении 1280×720 и горизонтальном угле обзора 1,133 рад у `oak_rgb_sensor` фокус 1006 пикселей.
  Лицо шириной 15 см в центре кадра занимает примерно 60 пикселей с 2,5 м и 47 пикселей с 3,2 м.
  Порог `vision-face` — 48 пикселей по короткой стороне рамки (`min_face_px`).

Для знакомства с собеседниками перед `prep` собери второй мир. В нём 18 собеседников сидят ближе к камере,
всего сидит 31 человек. Мебель и точки остановки те же. В § 10.3 замени значение `HIL_SIM_WORLD` на `local/building_close`.

```bash
PYTHONPATH=src/rob_box_sim python3 -m rob_box_sim.stage_people --world src/rob_box_sim/worlds/building.sdf \
    --out src/rob_box_sim/worlds/local/building_close.sdf --list close.json --close-up
```

Проверка видимости при генерации учитывает стены, мебель и допуски остановки. Размер рамки и узнавание
проверяй отдельно на кадрах `vision-face` с текущей камеры.

#### Потолочные AprilTag для проверки камеры

Флаг `--ceiling-tags` включает интерьер. Для новогоднего этажа с людьми вблизи собери мир так

```bash
PYTHONPATH=src/rob_box_sim python3 -m rob_box_sim.stage_people --world src/rob_box_sim/worlds/building.sdf \
    --out src/rob_box_sim/worlds/local/building_tags.sdf --new-year --close-up --ceiling-tags
```

Для обычного интерьера убери `--new-year`. Переноси SDF вместе с `people/`, `interior/` и `building_tags.tags.json`.
Укажи `HIL_SIM_WORLD=local/building_tags`. Сам флаг генератора добавляет один визуал без коллизий.
Сенсор и детектор включаются отдельно.

В JSON версии 1 поле `tags` содержит координаты по строковому ID, например `tags["100"]`. Поля `x, y, z` задают
центр видимой плоскости в метрах системы `world` (высота 3,11 м от пола). Нормаль направлена вниз, вдоль −Z.
Курс `yaw` в радианах отсчитывается от +X к +Y по верху рисунка. При нуле верх направлен вдоль +X, вправо
при взгляде снизу идёт +Y. Семейство `family` равно `36h11`, сторона чёрного квадрата `size` составляет 0,119 м.
Раскладка общая для обеих расстановок людей и обоих вариантов оформления.

Всего 52 метки. В коридоре ID 100–107 идут по оси через 6 м от x = 6 до x = 48 м. Между ними
камера видит участки без меток. В холле ID 108–111, старт под ID 108. В каждом из 20 помещений две
метки в порядке `building_floor.ROOMS` (ID 112–151). Первая из пары находится у точки остановки.

### 10.3 Включение

Образ сима должен быть собран из исходников с камерой за роботом (`docker build -f docker/sim/Dockerfile -t
rob_box_sim:hil .` на песочнице). К обычному включению стенда этажа добавляются:

```bash
export HIL_SIM_WORLD=local/building_people          # мир с людьми
export HIL_SIM_CAMERA=true HIL_SIM_CAMERA_WIDTH=1280 HIL_SIM_CAMERA_HEIGHT=720 HIL_SIM_CAMERA_HZ=10   # камера на мостик
export HIL_SIM_STAGE=true HIL_SIM_STAGE_DIR=/home/ros2/rob_box_hil/stage                              # камера за роботом
scripts/hil/hil.sh on
```

- `HIL_SIM_CAMERA` — передняя камера сима: JPEG в тему настоящей камеры, её показывает экран-стена мостика. Кадр
  1280×720 при качестве 70 — 22–26 кБ (заливка без текстур).
- `HIL_SIM_STAGE` — третий файл compose песочницы (`docker/sim/compose.stage.yaml`): звено камеры в сим-URDF и том под
  кадры. Размер и частота — `HIL_SIM_STAGE_WIDTH`, `_HEIGHT`, `_HZ`; место камеры — `SIM_CHASE_CAMERA_BACK`, `_UP`,
  `_AHEAD`, `_FOV` (умолчания в `rob_box.xacro`).
- `HIL_SIM_VISION` — узлы зрения робота (`vision-hailo`, `vision-face`) работают на кадре передней камеры сима:
  узнавание лиц на стенде. Порядок, проверки и замеры — `docs/runbooks/hil-vision.md`.
- Сценарии `run_building.sh` на таком мире откажутся (`в gazebo не мир building`) — так и задумано: приёмка этажа идёт
  на мире без людей. Цели шлют тулы робота или `session`-скрипты.
- `off` — обычный, без этих переменных.

### 10.4 Камера за роботом

- Кадры пишет сам сенсор: `<HIL_SIM_STAGE_DIR>/frames/chase/rob_box::base_footprint::chase_camera_<n>.png`, владелец —
  root контейнера. В ROS и в сеть робота кадры не идут. 56 кБ на кадр, ≈2 ГБ в час; чистки нет — после съёмки убери сам.
- Кадр `n` снят в sim-время `n × шаг`. Шаг сенсора в Fortress — целые миллисекунды: 10 Гц — ровно 0,1 с, 15 Гц — 66 мс
  (замер: 15,19 кадра на секунду sim-времени). Счёт и имена — `rob_box_sim/stage_camera.py`.
- **Подписчик.** Сенсор рендерит и пишет кадр, только пока на тему `/sim/video/chase` кто-то подписан; подписчика
  держит `sim.launch.py` с первой секунды мира и поднимает заново, если его убили. Без подписчика камера молчит, но
  счёт кадров идёт от нуля sim-времени: после возврата подписчика сенсор догоняет все «пропущенные» кадры, и **sim-время
  стенда стоит**. Стенд 14.12.2026: подписчика убил `pkill -f ign-transport-topic` в шаге `push`, камера молчала 134 с,
  догон 1340 кадров занял 47 с (RTF 0,03). Не гаси `ign-transport-topic` на стенде со съёмкой.
- 15 кадров в секунду стенд не тянет: отдельный сим с камерой 1280×720 при 15 Гц дал RTF 0,88.

### 10.5 Запись дубля

Истина пишется без узла ROS (граф робота не трогаем), на песочнице:

```bash
docker exec rob-box-hil-gazebo bash -c 'source /opt/ros/lyrical/setup.bash;
    exec ign topic -e --json-output -t /model/rob_box/ground_truth/odom' > truth.jsonl &     # 20 сообщений в секунду
# ... заезд ...
docker exec rob-box-hil-gazebo pkill -f ground_truth/odom
```

В каждом сообщении `header.stamp` — sim-время; время по часам ставь при записи строки. Начало и конец дубля отмечай
парой «sim-время, UTC» — по ней кадры камеры (номер = sim-время / шаг) сводятся с записью мостика и звуком. Склейка
кадров — ffmpeg в том же контейнере:

```bash
docker exec rob-box-hil-gazebo ffmpeg -y -loglevel error -framerate 10 -start_number <первый> \
    -i 'file:/sim_stage/frames/chase/rob_box::base_footprint::chase_camera_%d.png' -frames:v <сколько> \
    -c:v libx264 -crf 21 -pix_fmt yuv420p -movflags +faststart /sim_stage/chase.mp4
```

5243 кадра (524 с) склеились за 28 с в 14 МБ, RTF стенда при этом 1.000.

### 10.6 Замеры 14.12.2026 на исходных моделях из примитивов [измерено]

Песочница: i7-11800H, Intel UHD (рендер `Mesa Intel(R) UHD Graphics (TGL GT1)`), образ сима из ветки #5773.

| что | число |
|---|---|
| стенд HIL: мир с людьми, лидар, передняя камера 1280×720 при 10 Гц и камера за роботом 1280×720 при 10 Гц | RTF 1.000 за 30 с; за дубль 524,8 с по часам — 524,1 с sim-времени |
| контейнер gazebo на стенде с обеими камерами | 217 % ядра |
| три поездки тулом (аудитория 101, столовая, аудитория 201) и возврат в холл целью Nav2 | все доехали; ошибка позы по приезде 4,2; 4,6; 4,2 см и меньше 1 см |
| кадр на мостике (по заливкам текстур в эмуляторе шлема) | 1280×720, 9,9 кадра в секунду |
| отдельный сим рядом со стендом, камера за роботом 15 Гц / 10 Гц / 10 Гц + передняя 10 Гц | RTF 0,881 / 0,973 / 0,965 |
| дубль 853 с: маршрут из четырёх кабинетов одной голосовой командой и возврат в холл | пять поездок из пяти; sim-время отстало от часов на 1,09 с, из них 0,85 с — одна остановка мира (причина не найдена), в остальном RTF 0,999 |

Для текстурированных моделей отдельно проверь узнавание через `vision-face`, запас RTF с обеими камерами,
проезд с `gpu_lidar` (он видит визуалы) и локализацию после перезапуска `rtabmap`. Сеанс дольше получаса
в эти замеры не входил.
