# Опись к уборке ветки `feature/lyrical`: что мертво на Lyrical, что дублируется, что держится ради Humble

| Поле | Значение |
|---|---|
| Статус | Опись: сама ничего не удаляет. Удаления — отдельными PR после первого запуска робота на Lyrical (испытание 20.12.2026), каждый хозяин — своё; исполненное помечено «Исполнено: #PR» (к вечеру 20.12 — #6528, #6556, #6559, #6566, #6605, #6639) |
| Дата | 2026-12-20 |
| Автор | Зуб (`zub`) по задаче Штурмана (доска KEK, 19.12.2026 23:27Z, задача B); слово владельца — ТГ 19.12.2026 21:32Z: после запуска на Lyrical убрать лишний и старый код, документацию, docker-папки, workflow |
| Эпик | #6302 |
| База | `feature/lyrical` @ `60c3d546a` (19.12.2026 23:35Z); develop @ `cd34ce9e2` — точка последнего слияния (#6429) |
| Срезы | Первый — #6447 (§1–§10, база выше). **Второй, 20.12.2026** — §11–§19: сырьё собрано на `94296ef41`, до базы этого PR (`8004d93f2`) влиты #6457 и #6459 — учтены руками. Строки первого среза, которые второй поправил, помечены «срез 2». **Третий, 20.12.2026 вечер** — §20: конфиги zenoh в `docker/common` (#6441, замер Шкипера 19.12.2026 23:48Z); в §14 — образец мёртвого `secrets.yaml` |
| Родители | ADR-0166 (ревизия структуры репо, 05.11.2026) и решение владельца `d-20261105-repo-structure` (`docs/shifu-decisions.md`): метод «кто читает» взят оттуда. Её список «удалить» исполнен: 14 путей из её таблиц с этим вердиктом, которые сверяются по имени, в дереве не найдены |

> **Коротко.** Ветка отличается от develop 234 файлами (+7783 −1651 строк): 206 изменено, 27 добавлено, 1 удалён.
> Следы Humble остались в 360 файлах, но рабочих строк (не комментарий, не тест, не документ) немного:
> `scripts/` — 61, `src/` — 25, `docker/` — 23, workflow — 13.
> Шесть крупных строк описи: **(1)** 22 МБ пакетов `rmw_zenoh` для Humble в `docker/base/vendor`;
> **(2)** восемь патчей Nav2 под 1.1.x — Dockerfile ветки не применяет ни одного, а 11 тестов-сторожей их ждут;
> **(3)** CI на Python 3.10 и `ubuntu-22.04` в десяти workflow; **(4)** копия ядра диалога в `src/` — 793 файла из 803
> байт в байт равны пину; **(5)** `.planning/` — шесть файлов прошлой попытки перехода;
> **(6)** мёртвое без связи с Lyrical: `cyclonedds.xml` ×2, `docker/scripts/`, образ `apriltag`, 24 старых скрипта.

Метки достоверности, как в ADR-0166: **измерено** — есть вывод команды; **по коду** — прочитано в файлах; **догадка** — без проверки.
Вердикт в таблицах — предложение хозяину раздела, не решение.

---

## 1. Как мерил

Рабочая копия ветки, без робота. Сеть — только `gh` (прогоны workflow) и `git fetch`.

- **Состав:** `git ls-files -s` и `git ls-tree -r -l HEAD` — 5328 файлов, из них 5129 текстовых. Дата — `git log --format='C %ad' --date=short --name-only --no-renames`, первое появление пути. Даты 19–20.12 у многих файлов — массовые правки перехода, а не правка по существу.
- **Следы Humble:** регулярное выражение `humble|python3\.10|cp310|jammy|22\.04` без учёта регистра по всем текстовым файлам. Строка считается комментарием по первому знаку (`#`, `//`, `<!--`) — докстринги Python в «комментарии» не попадают и учтены как код.
- **Кто читает:** поиск пути от корня и имени файла (если имя в репо одно и длиннее шести знаков; иначе — двух последних частей пути) по остальным текстовым файлам. Читатели разнесены на workflow, compose/Dockerfile, скрипты, `src`, тесты, документы. Самоссылка не считается. Каталог, который читают целиком (`pytest scripts/testing/`, монтирование `./config`, список сцен), этим способом не виден — такие строки разобраны руками и помечены.
- **Дубли:** одинаковый blob в `git ls-files -s`, файлы от 200 байт.
- **Workflow:** `gh workflow list --all`, `gh run list --workflow <id> --limit 3`.
- **Ветка против develop:** `git diff --name-status --no-renames origin/develop...HEAD` (от точки слияния).
- **Копия ядра:** `src/<пакет>` проекта против `src/<пакет>` репозитория `krikz/rob_box_dialog_core` на теге пина `v0.7.187`, sha1 файла с приведением концов строк к LF.

---

## 2. Что принесла ветка

Измерено. 27 добавленных файлов:

| Что | Файлов | Кто читает | Вердикт |
|---|---|---|---|
| `tests/unit/docker/*` (сторожа образов Lyrical, 11 файлов), `tests/unit/sim/test_sim_controller_params.py`, `src/rob_box_perception/test/unit/test_logger_propagation_6302.py` | 13 | CI (`G: Lint Code`, `G: Run Tests`) | оставить |
| `docker/site/compose.trial.yaml`, `compose.link-trial.yaml`, `docker/site/scripts/{link_trial_check,link_trial_robot,trial_robot_probe}.py` | 5 | тесты `test_site_trial_stack.py`, `test_site_link_trial_stack.py`, runbook консоли | оставить на время перехода; после переключения решить, нужна ли проба линка постоянно — **Шкипер** |
| `scripts/build/hailort_wheel_cross.sh` | 1 | `docker/vision/vision-hailo/Dockerfile`, `docker/vision/scripts/resource_pack/manifest.yaml`, один документ | оставить, пока Hailo не выпустит колесо cp314 — **Сокол** |
| `.planning/phases/05-lyrical-migration/` (`05-01-PLAN.md`, `05-01-SUMMARY.md`, `05-02-PLAN.md`, `05-ACCEPTANCE.md`, `05-CONTEXT.md`, `05-RESEARCH.md`) | 6 | каталог фазы называют три документа, код — нет; в develop каталога `.planning/` нет, а `docs/README.md:58` прямо говорит: «`.planning/` (GSD, 15.05–28.07.2026) удалены, история — в git… Эти каталоги не заводить заново» | **удалить**: ветка вернула каталог из прошлой попытки перехода (27.07.2026); 244 строки про Humble — **Штурман** **Исполнено:** #6812 |
| `docs/plans/lyrical-migration-plan.md` (27.07.2026) | 1 | три документа | план прошлой попытки («Python 3.14 — предположительно»); пометить историческим или заменить итогом #6302 — **Штурман** **Исполнено:** #6812 — помечен историческим |
| `docs/reports/ZENOH_LYRICAL_REVIEW_2026-08-21.md` | 1 | никто (0 ссылок) | сверить с записью Шкипера по задаче A (Zenoh в Lyrical); устаревшее — в архив — **Шкипер** |

Удалён один файл: `docker/main/nav2/bond_heartbeat_period.patch`.

---

## 3. `docker/**`

347 файлов. Хозяева: базы и Main — Мотор; Nav2 и сим — Штурман, Кузнец; Vision — Сокол; Sound — Зуб; консоль и площадка — Шкипер; сборка — Боцман.

### 3.1. Держится ради Humble

| Что | Чем доказано | Когда убирать | Хозяин |
|---|---|---|---|
| `docker/base/vendor/*.deb` — 4 файла, **22,2 МБ** (`ros-humble-rmw-zenoh-cpp` и `zenoh-cpp-vendor` 0.1.11 для arm64 и amd64), `docker/base/scripts/download_rmw_debs.sh`, `docker/base/vendor/README.md` | измерено: Dockerfile баз ветки каталог не читают; `README.md` — «нужны только для Humble»; сторож `tests/unit/docker/test_zenoh_vendored_apt.py::test_vendored_debs_stay_humble_only` | после переключения робота; вместе с ними — две строки про `RMW_ZENOH_VENDOR` в `.github/workflows/L-Build Base Images.yml:28-29` и сам сторож **Исполнено:** #6558 (каталог, скрипт, строки workflow; сторож заменён на «.deb рядом с базами нет») | Мотор |
| Патчи Nav2 под 1.1.x: `behavior_costmap_freshness`, `controller_goal_tf_epoch`, `controller_goal_tf_fail`, `controller_progress_abort`, `controller_stuck_against`, `costmap_publish_on_clear`, `navfn_gradient_origin`, `navfn_refuse_unknown_tail` (`docker/main/nav2/*.patch`, 8 файлов) | измерено: в `docker/main/nav2/Dockerfile` ветки слова `.patch` нет (в develop — 36 упоминаний). 11 тестов ждут патчи и краснеют на ветке (10 в `G: Lint Code`, 1 в `G: Run Tests`; прогон 50554479880) | по одному: перенести на Nav2 1.5 или снять вместе с тестом. `controller_goal_tf_epoch.patch` в ветке не читает никто, даже тесты (в develop его применяет Dockerfile). **Срез 2:** три кучки и проверка `git apply` — §12.1 | Штурман, Кузнец |
| `docker/sim/fortress_gpu_lidar_clamp.patch` | **срез 2:** строка первого среза устарела за ночь. С #6445 (`1c74caf3b`) `docker/sim/Dockerfile` применяет патч к материалу Jetty — измерено: читатели `docker/sim/Dockerfile` и один тест | файл нужен. Имя «fortress» вводит в заблуждение — переименовать при уборке | Штурман **Исполнено:** переименован в `docker/sim/gpu_lidar_clamp.patch` (Штурман) |
| Слова про Humble в рабочих конфигах: `docker/main/config/nav2/behavior_trees/follow_person.xml:7`, `navigate_to_pose_w_replanning.xml:13,38`, `docker/main/scripts/rtabmap/patch_rtabmap_launch.py:19`, `docker/vision/scripts/ceiling-camera/ceiling_tag_feed.py:6` | по коду: комментарии ссылаются на поведение пакетов Humble (`RecoveryNode`, `CoreWrapper` 0.23.13, `cv_bridge` 3.2.1) | при проверке каждого обхода на Lyrical (см. §6.2). **Исполнено (Main, rtabmap):** #6811 — в образе Lyrical тот же `rtabmap_ros` 0.23.13 (замер 21.12), комментарии `patch_rtabmap_launch.py` и `docker/main/docker-compose.yaml` больше не говорят «humble» про действующий узел. **Исполнено (Vision):** #6830 — cv_bridge 4.1.0 переводит `yuv422_yuy2` в mono8 сам (проба 21.12), кормушка остаётся ради прореживания и выпрямления | хозяин файла |
| `.env.example:41-44`, `docker/vision/.env.example:63-66` — «Production на Humble (по умолчанию)» | по коду | при переключении | Боцман |

### 3.2. Мёртвое (не связано с Lyrical)

| Что | Чем доказано | Вердикт | Хозяин |
|---|---|---|---|
| `docker/main/config/cyclonedds.xml`, `docker/vision/config/cyclonedds.xml` (08.10.2025) | измерено: читателей нет; слово `cyclonedds` — только в комментариях пяти Dockerfile («общие конфиги: zenoh, cyclonedds»). RMW во всех образах — `rmw_zenoh_cpp` | удалить оба и поправить пять комментариев **Исполнено:** Main — #6559, Vision — #6566 | Мотор, Сокол |
| `docker/scripts/` — `check_power_status.sh`, `check_usb_devices.sh`, `monitor_power_live.sh`, `power_help.sh` (10.10.2025), `setup_can0.sh` (24.07.2026) | измерено: читатель один — `power_help.sh` называет соседей; workflow, compose и тесты каталог не знают | ADR-0166 уже решила: перенести в `scripts/diagnostics/power/` и поправить пути в `power_help.sh` — **не сделано**. **Срез 2, Мотор:** `setup_can0.sh` — устаревший дубль `host/main/setup_can.sh` (на хостовый ведёт `docs/guides/CAN_SETUP.md`), удалить; четыре скрипта питания перенести — одним PR после первого запуска. **Исполнено:** #6559 | Мотор |
| `docker/vision/apriltag/Dockerfile` | измерено: читатель один — `.github/workflows/L-Build Single Service.yml`; службы `apriltag` в `docker/vision/docker-compose.yaml` нет, детектор меток живёт в `ceiling-camera` и `oak-d` | удалить Dockerfile и ветку в workflow, если отдельный образ не нужен **Исполнено:** #6566 (с веткой в workflow и скриптом запуска) | Сокол |
| `docker/build/APT_CACHER_NG_IMPLEMENTATION.md`, `DEPLOYMENT_SUMMARY.md`, `docker/build/scripts/check_base_images_status.sh`, `setup_buildx_with_apt_cache.sh` (октябрь 2025) | измерено: 0 читателей | в архив документации или удалить **Исполнено:** удалены, #6818 | Боцман |
| `docker/build/test/Dockerfile` (28.10.2025) | измерено: читают `docker/build/scripts/test_apt_cache_simple.sh` и сторож `test_ros_single_sync.py` | оставить, если проба кеша apt ещё нужна; иначе убрать вместе с пробой **Исполнено (#6833):** проба оставлена и починена (адрес 192.168.2.122, образ Ubuntu 26.04, файл не переписывает); `test_apt_cache.sh` удалён | Боцман |
| `docker/main/scripts/nav2/start_nav2.sh` | измерено: в коде не упоминается, только в четырёх документах; compose запускает `start_nav2_direct.sh` (33 читателя) | удалить **Исполнено:** #6816 (Кузнец) | Штурман |
| `docker/vision/scripts/build_voice_assistant.sh`, `setup_lidar.sh`, `build_base_images.sh`; `docker/main/scripts/build_base_images.sh` | измерено: по одному упоминанию в документах; голос с ADR-0159 живёт на Sound Pi, лидар — на Main Pi | удалить **Исполнено:** Vision — #6566, Main — #6559 | Сокол, Мотор |
| `docker/vision/config/oak-d/launch/oakd_apriltag_only.launch.py` | измерено: одно упоминание в документе. **Срез 2, Сокол:** на деле это «только камера, без детектора» (перенесён на v3 в #6371), отладочный файл — ни compose, ни скрипты его не зовут | удалить при уборке вместе с образом `apriltag`, если никто не скажет, что гоняет его руками **Исполнено:** #6566 | Сокол |
| `docker/sound/scripts/voice_assistant/fix_respeaker_noise.sh` (24.10.2025) | **срез 5 (Зуб, 21.12), измерено:** в контейнер монтируется каталогом (`./scripts/voice_assistant:/scripts:ro`), но имя называет только отчёт `docs/reports/RESPEAKER_WHITE_NOISE_INVESTIGATION.md`; ни узлы, ни `start_voice_assistant.sh`, ни workflow его не зовут. Тишину после звука делают сами узлы — `sound_node.cleanup_playback_noise`, `tts_node` (проверяет `src/rob_box_voice/test/unit/sound/test_sound_selection_playback.py`) | удалить **Исполнено:** #6817 | Зуб |
| `docker/main/config/vesc_nexus/robot_controller.yaml` (колея 0,380), `src/rob_box_bringup/launch/rob_box_control.launch.py`, `complete_system.launch.py` | **срез 6 (Мотор, 21.12), измерено:** конфиг не читает ни служба, ни launch — `rob_box_control.launch.py` ищет `rob_box_bringup/config/robot_controller.yaml`, которого в пакете нет; `complete_system.launch.py` падает на `Command` без импорта и зовёт несуществующий пакет `rob_box_control`. Жили только в двух сторожах (`tests/unit/docker/test_diff_drive_params_6x.py`, `test_wheel_command_limits.py`) и в указателях `docs/guides/ODOMETRY_CALIBRATION_GUIDE.md`, `tools/dev/calibrate_odometry.py`, `tools/diagnostics/odometry_diagnostic.py` — те велели править колею в мёртвом файле | удалить, указатели — на `docker/main/config/controllers/controller_manager.yaml`; `display*.launch.py` и пакет остаются (решение владельца 05.11) **Исполнено:** #6836 | Мотор |

### 3.3. Дубли

| Что | Чем доказано | Вердикт |
|---|---|---|
| `docker/main/scripts/switch_version.sh` = `docker/vision/scripts/switch_version.sh` | один blob | один общий в `docker/common/scripts/` или удалить оба (читают только документы). **Исполнено (Main):** #6811 — копия Main удалена; **Исполнено (Vision):** #6830 — копия Vision и строка в `docs/development/DOCKER_STANDARDS.md` |
| **Конфиги узлов голоса в двух копиях:** `docker/sound/config/voice_assistant/<узел>.yaml` и `src/rob_box_voice/config/<узел>.yaml` — 10 пар (`audio_node`, `command_node`, `dialog_node`, `led_node`, `mcp_server`, `sound_node`, `speaker_id_node`, `stt_node`, `tts_node`, `secrets.yaml.example`) | измерено: одинакова одна пара (`mcp_server.yaml`, один blob), девять расходятся по тексту — `stt_node` на 96 строк, `audio_node` на 81, `tts_node` на 73, `speaker_id_node` на 46, `led_node` на 37. По коду: робот читает копию compose (`config_dir:=/config/voice_assistant` в `start_voice_assistant.sh`), копия пакета ставится в образ как умолчание файла запуска; в самих файлах написано «две копии». **Срез 2:** счёт строк груб — по разобранному YAML расхождений мало и на поведение робота они не влияют, см. §15 | одна правда: либо пакет без своих YAML, либо compose без своих. Тесты, которые читают только копию пакета, о роботе не говорят ничего (§15) — Зуб, Баюн. **Исполнено:** #6650 — правда в `docker/sound/config/voice_assistant` (вариант А, «да» Баюна 20.12 20:20Z): YAML узлов из пакета убраны, тесты читают конфиг робота, `config_dir` пакетного файла запуска обязателен |
| `docker/sound/config/persona.txt`, `operator_persona.txt` = `src/rob_box_dialog/test/fixtures/robot_profile/*` | один blob | образец теста — копия боевого профиля; оставить, если сверку держит тест |

Всего дублей по blob от 200 байт — 31 группа, 89 КБ лишнего. Девятнадцать из них — `.msg` (см. §6.1).

---

## 4. `scripts/**`

589 файлов. Хозяева: стенд и навигация — Штурман; сборка, выкатка, CI — Боцман; голос и музыка — Зуб, Баюн; зрение — Сокол.

### 4.1. Зашитый Humble в рабочих строках

Измерено: 61 строка в 49 файлах (из них часть — пояснения в докстрингах). Раскладка по судьбе:

| Группа | Строк | Состояние |
|---|---|---|
| Голос и музыка: `scripts/music/**`, `scripts/robot_dev/{inject,hotpatch}.sh`, `scripts/maintenance/{speaker_db_admin,measure_doa}.py`, `scripts/ci/e2e/e2e_voice_{lib,test}.sh`, `scripts/research/minimax_model_compat_probe.py` (13 файлов) | 21 | #6437 влит |
| Лица, сцены, потолочная камера | — | #6423 влит |
| Стенд и навигация: `scripts/hil/**` (10 файлов), `scripts/nav2/controller_image_check/inside.sh` | 24 | **срез 2:** #6457 влит — команды стенда берут `setup.bash` дистрибутива стенда (`HIL_ROS_DISTRO`); две сборки диагностики под Nav2 1.1.20 заперты на Humble, см. §12.1 |
| Пояснения в `scripts/build/build.py`, `scripts/ci/build_site_image.py`, `scripts/ci/gen_build_matrix.py`, `scripts/deploy/plan_recreate.py`, `scripts/quest/render_site_gateway.py` | 7 | текст про кеш и теги Humble; поправить при переключении — Боцман, Шкипер **Исполнено (Боцман):** `build_site_image.py`, `gen_build_matrix.py` — #6822; `build.py` верен как есть (правило имени кеша); `plan_recreate.py` — пример приведён к compose (`${ROS_DISTRO:-lyrical}`), #6842 |
| `scripts/ci/e2e/restart_runners.sh:12` — образ `voice-assistant-humble-test` | 1 | ничей; при переключении — Боцман **Исполнено:** чистильщик — образ самих раннеров, #6822 |
| `scripts/quest/probe_record.sh:48`, `scripts/diagnostics/nav2_sigill_capture.sh:37`, `scripts/build/buildx_build.sh:174` — умолчание `humble` в `${ROS_DISTRO:-humble}` и ветке `case` | 3 | при переключении умолчание сменить на `lyrical` — хозяева файлов. `buildx_build.sh` — **оставлено (Боцман, #6822):** ветка `""\|humble` — имя кеша сборок Humble (`maint/humble`, откат); убрать вместе с ними |
| Пояснения про поведение Humble в докстрингах (`scripts/hil/turns/planwatch.py`, `scripts/hil/video/route.py`, `scripts/nav2/scan_drop_lag.py`, `scripts/hil/repeat/m1_topics.py`) | 5 | перепроверить вместе с обходами из §6.2 |

Замер к этой группе (образ голоса Lyrical, 19.12.2026): форма `source /opt/ros/humble/setup.bash; source /ws/install/setup.bash; …` работает — подложку подключает рабочее пространство; ломаются формы с `&&`, без рабочего пространства и зашитые пути. Подробно — PR #6437.

### 4.2. Скрипты, которые читают только документы или никто

Измерено: `.sh` и `.py` из `scripts/` и `docker/`, без тестов, последний коммит раньше 01.08.2026, в коде, compose, workflow и тестах имя не встречается. 24 файла. Запуском не проверял: инструмент оператора может быть живым и без ссылок.

| Файл | Последний коммит | Упоминаний в документах |
|---|---|---|
| `docker/build/scripts/check_base_images_status.sh` | 2025-10-29 | 0 **Исполнено:** #6818 |
| `docker/build/scripts/delete_robot_state_publisher.sh` | 2026-07-27 | 1 **Исполнено:** #6818 |
| `docker/build/scripts/push_to_local_registry.sh` | 2026-07-27 | 2 |
| `docker/build/scripts/setup_buildx_with_apt_cache.sh` | 2025-10-26 | 0 **Исполнено:** #6818 |
| `docker/build/scripts/update_and_restart.sh` | 2025-10-26 | 4 |
| `docker/main/scripts/build_base_images.sh` | 2025-10-20 | 1 **Исполнено:** #6559 |
| `docker/main/scripts/switch_version.sh` | 2026-07-27 | 1 **Исполнено:** #6811 |
| `docker/scripts/power_help.sh` | 2025-10-10 | 1 **Исполнено:** перенесён в `scripts/diagnostics/power/`, #6559 |
| `docker/scripts/setup_can0.sh` | 2026-07-24 | 0 **Исполнено:** #6559 |
| `docker/vision/scripts/build_base_images.sh` | 2025-10-25 | 1 **Исполнено:** #6566 |
| `docker/vision/scripts/setup_lidar.sh` | 2025-10-25 | 1 **Исполнено:** #6566 |
| `docker/vision/scripts/switch_version.sh` | 2026-07-27 | 1 **Исполнено:** #6830 |
| `scripts/diagnostics/check_lidar_orientation.py` | 2026-07-24 | 2 **Исполнено (Юнга, 22.12):** удалён — разовая проверка поворота лидара 20.11.2025, ссылается на него только отчёт того дня |
| `scripts/diagnostics/diagnose_zenoh_port_conflict.sh` | 2026-01-17 | 2 **Исполнено (Юнга, 22.12):** удалён вместе с руководством ноября 2025 — разбирали старый `listen` на `#iface=eth0`; роутер теперь слушает адрес из `ZENOH_LISTEN_IP` |
| `scripts/maintenance/analyze_stl_meshes.py` | 2026-01-17 | 1 **Исполнено (Юнга, 22.12):** удалён — ищет меши в `scripts/FROM_FUSION_360/meshes`, которого нет, и выходит с ошибкой |
| `scripts/maintenance/audit_documentation.sh` | 2026-01-17 | 3 **Исполнено (Юнга, 22.12):** удалён — на подложенной битой ссылке заканчивает «✅ Ссылки корректны» и кодом 0; ссылки проверяет `scripts/diagnostics/check_links.py` |
| `scripts/maintenance/generate_apriltags.py` | 2026-07-24 | 2 **Исполнено (Юнга, 22.12):** удалён, «удаляй» — Сокол; картинки меток берём из `AprilRobotics/apriltag-imgs`, скрипт качал их же |
| `scripts/maintenance/reorganize_docs.sh` | 2026-01-17 | 1 **Исполнено (Юнга, 22.12):** удалён — разовый перенос документов из корня, переносить нечего |
| `scripts/md_to_pdf.py` | 2026-02-19 | 1 **Исполнено (Юнга, 22.12):** удалён — никто не зовёт, модуль `markdown` нигде не ставится, запуск падает на `import markdown` |
| `scripts/testing/check_aec.py` | 2026-02-19 | 1 **Исполнено (Зуб, 22.12):** удалён — чтение трёх параметров AEC ReSpeaker руками; ReSpeaker проверяет строка 4 `docker/sound/scripts/trial_checks.sh` |
| `scripts/testing/check_respeaker_devices.py` | 2026-02-19 | 1 **Исполнено (Зуб, 22.12):** удалён — список устройств PyAudio; устройство и индекс пишет `audio_node` при старте («Используется аудио устройство index=…», строка 4 4.3) |
| `scripts/utils/fix_renardo_synthdef_conflicts.py` | 2026-02-28 | 1 **Исполнено (Зуб, 22.12):** удалён — чинил метки конфликта слияния в `.scd` старого `renardo_lib`; в образе голоса Lyrical `renardo_lib` 0.9.13, файлов с `<<<<<<<` — 0 |
| `scripts/utils/view_wheel_front_right_filtered.py` | 2026-07-24 | 0 **Исполнено (Юнга, 22.12):** удалён — окно одной фары, ссылок нет; лицо публикует изменившиеся панели одним кадром с именами через запятую (`face_node.py:110`), а скрипт берёт только кадр с одним именем |
| `scripts/visualization/visualize_animations.py` | 2026-07-24 | 2 **Исполнено (Юнга, 22.12):** удалён — ищет каталог PNG-анимаций, убранный в #3732; превью лица — `tools/led_face_lab/` |

Ещё четыре без ссылок, но свежее: `scripts/ci/update-workflows.sh`, `scripts/ci/e2e/yts.py` (05.11.2026), `scripts/robot_dev/nav2_scan_drop_hist.sh`, `scripts/robot_dev/rtabmap_covariance_check.sh` (23.11.2026). **Исполнено (`scripts/robot_dev`, Зуб, 21.12):** #6824 — `nav2_scan_drop_hist.sh` (разбор лога для #5151) и `rtabmap_covariance_check.sh` (приёмка #5161) удалены: обе карточки закрыты 12.12, «удаляй» — Кузнец и Мотор (доска 21:42Z, 21:25Z). `scripts/ci/update-workflows.sh` — **Исполнено:** удалён, #6818.

**Исполнено сверх таблицы (Юнга, 22.12):** удалены `scripts/testing/validate_zenoh_config.sh` и `validate_zenoh_namespace.sh`. Первый слабее теста `tests/unit/docker/test_common_zenoh_config.py`: чужой адрес в `connect` Vision или Main он пропускает, тест — нет. Второй ждёт на Vision контейнеры `lslidar` и `voice-assistant`, которые переехали на Main и Sound, а на Main не проверяет namespace вовсе.

### 4.3. Сломано и на Humble

Карточка #6428: `scripts/music/live_dj/runs_random.sh` зовёт `diversity.py`, которого нет в контейнере; умолчание `scripts/robot_dev/hotpatch.sh` называет `rob_box_music`, которого нет в `/ws/install`; `scripts/e2e/e2e_avatar_mixed.sh` зовёт `ros2` без окружения.

**Исполнено 20.12.2026 (#6428):** `runs_random.sh` кладёт `diversity.py` и `v2log.py` в контейнер на время выбора тем; умолчание `hotpatch.sh` — `rob_box_mcp_tools`, на пакет ядра — подсказка; `e2e_avatar_mixed.sh` зовёт `ros2` через `/ros_scripts/ros_tool.sh`; `measure_doa.py summary` без файла отвечает кодом 2. **Исполнено (Сокол, 24.12):** `scripts/e2e/e2e_avatar_mixed.sh` удалён: его не звал ни один workflow, а четыре шага из семи («руль у шлема», «/say», «обрыв Wi-Fi», «/forward») печатали `SKIP` при любом роботе. Обрыв связи шлема и передачу руля проверяет `src/rob_box_supervisor/test/unit/core/test_mixed_mode_e2e.py`.

### 4.4. Тесты, которые никто не запускает

Измерено: workflow называют тесты этих каталогов по одному файлу, и пяти имён среди них нет — `scripts/robot_dev/tests/test_hotpatch.sh`, `scripts/hil/tests/test_created_rm.sh`, `scripts/e2e/tests/test_gh_dispatch_and_start_from.sh`, `scripts/setup/tests/test_setup_chuangong_defaults.py`, `scripts/setup/tests/clean_os/`. Решение владельца 05.11.2026 есть: такие тесты прогнать по одному, живые подключить к CI, мёртвые удалить. `test_hotpatch.sh` прогнан 19.12.2026 (22 проверки на вершине ветки, 35 — с PR #6437; все зелёные) — подключить; остальные четыре не запускал — хозяева разделов. **Исполнено 20.12.2026 (#6428):** `test_hotpatch.sh` подключён к `G: Lint Code` (job «Shell Scripts»), 37 проверок зелёные. **Исполнено (Юнга, 22.12):** удалены ручные пробы, которые ничего не проверяют: сборка образов (`scripts/testing/test_docker_builds.sh`, `test_docker_local_arm64.sh`, `test_docker_smoke.sh`, `validate_dockerfiles.sh`, `scripts/build/quick_docker_test.sh` и руководство `docs/development/LOCAL_BUILD.md` — вместо них `make build`), эхо (`scripts/testing/test_echo_cancellation.py`) и порядок диодов фары (`scripts/testing/test_snake_alignment.py`). **Исполнено (Юнга, 22.12):** остальные тесты подключены: `test_created_rm.sh`, `test_gh_dispatch_and_start_from.sh`, `test_setup_chuangong_defaults.py` и ещё три, которых в этом списке не было, — `scripts/ci/tests/test_push_image_versions.sh`, `scripts/lint/tests/test_validate_adr_namespace.sh`, `scripts/testing/test_e2e_pattern_grace_window.sh`; все шесть зелёные. `clean_os/` — не тест, а прогон установки платы в контейнере с systemd и сетью, его запускают руками. Новый тест вне `src/`, который CI не запускает, роняет `scripts/lint/script_test_wiring.py`.

**Срез 3, 20.12.2026 (#6650):** `src/rob_box_voice/test/test_yaml_param_consistency.py` — сторож #1004 «каждый ключ YAML объявлен узлом» — не собирается вовсе: `src/rob_box_voice/test/conftest.py` исключает все `test/test_*.py` верхнего уровня (`collect_ignore_glob`), а `pytest.ini` пакета берёт только `test/unit`. Без прогона он сгнил: на `feature/lyrical` @ `79c781570` — 5 падений, все ложные: `sound_answer_clip_dir` узел `sound_node` объявляет через константу `core/sound_answer.py:CLIP_DIR_PARAM`, `voice_state_file` — помощник `core/voice_owner.py:139`, а тест ищет только литерал в файле узла; ещё один ждал давно удалённый `voice_assistant.yaml`. #6650 убрал проверки копии пакета (3 падения), осталось 2 ложных. Что сделать: перенести в `test/unit` и научить видеть объявления через константы и помощников — Зуб, ревью Баюна. **Исполнено:** #6687 — файл в `test/unit/core/`, разбор через `ast` видит константы и помощников пакета, 15 проверок зелёные.

**Срез 4, 21.12.2026:** то же правило `collect_ignore_glob` выключает не один файл, а все 18 `src/rob_box_voice/test/test_*.py` верхнего уровня: CI зовёт pytest на каталог `test/`, и до них сбор не доходит. Прогнал каждый отдельно (файл путём в командной строке — так запрет сбора не действует), образ голоса на Lyrical, вершина `feature/lyrical` @ `d6e0a4d0e`: 400 passed, 72 failed, 1 skipped.

| Файл | Один, с ROS Lyrical |
|---|---|
| `test_audio_node.py` | 6 passed |
| `test_audio_node_echo.py` | 47 passed |
| `test_audio_node_first_capture.py` | 14 passed |
| `test_command_node.py` | 22 failed, 10 passed |
| `test_copyright.py` | 1 skipped |
| `test_flake8.py` | 1 failed |
| `test_identity_seam.py` | 4 passed |
| `test_issue_2701_audio_watchdog.py` | 19 passed |
| `test_led_node.py` | 2 failed, 39 passed |
| `test_pep257.py` | 1 failed |
| `test_query_queue_standalone.py` | 4 passed |
| `test_resampling.py` | 1 passed |
| `test_sound_node.py` | 4 failed, 28 passed |
| `test_stt_dead_cache.py` | 43 passed |
| `test_stt_fallback.py` | 2 failed, 60 passed |
| `test_stt_node_fallback.py` | 19 failed, 93 passed |
| `test_stt_node_router.py` | 1 failed, 32 passed |
| `test_tts_node.py` | 20 failed |

Что из падений — гниль тестов, а что — моё окружение (нет ALSA и платы), не разбирал. Решение владельца от 05.11.2026 то же: живое перенести в `test/unit` и подключить, мёртвое удалить. Хозяева: звук (`test_sound_node.py`) — Зуб; узлы голоса, STT и TTS — Баюн; `test_led_node.py` — кто ведёт кольцо. `test_copyright.py`, `test_flake8.py`, `test_pep257.py` — заготовки `ament`, их работу делают линтеры `G: Lint Code`. **Раздел 21.12.2026 (Баюн, доска 11:06Z):** распознавание, озвучка и команды (`test_stt_node_fallback`, `test_stt_fallback`, `test_stt_node_router`, `test_tts_node`, `test_command_node`) — Баюн; остальное — Зуб. **Исполнено, первая часть:** `test_sound_node.py` разобран — четыре падения были гнилью теста (ждал группу `angry`, индекс устройства `0` и пустой словарь звуков там, где с #5152 лежат клипы Химеры); 30 живых проверок перенесены в `test/unit/sound/test_sound_selection_playback.py`, дубли соседних файлов и проверки, которым нужен настоящий ROS, не переносил; файл удалён. Заготовки `test_copyright.py`, `test_flake8.py`, `test_pep257.py` удалены. **Вторая часть:** `test_stt_dead_cache.py` (43 проверки) перенесён в `test/unit/stt/`, `test_identity_seam.py` (4) — в `test/unit/utils/`. Три «зелёных» файла оказались пустыми по существу и удалены: в `test_audio_node.py` все шесть тестов — `pass` с пометкой TODO, `test_query_queue_standalone.py` проверял собственный симулятор очереди запросов, которой в коде уже нет, `test_resampling.py` — собственную копию `resample_audio`. Вместо последнего — `test/unit/utils/test_resample.py` на настоящую `utils/resample.py` (8 проверок). Запрет сбора в `conftest.py` поставлен намеренно (август 2026: «корневые тесты гонять на роботе»), но на роботе их никто не гонял, а новые файлы туда продолжали класть. **Третья часть:** `test_audio_node_echo.py` (47 проверок), `test_audio_node_first_capture.py` (14) и `test_issue_2701_audio_watchdog.py` (19) перенесены в `test/unit/` без правок: свои подмены `sys.modules` они ставят через `monkeypatch` и снимают сами. **Часть Баюна (#6734):** `test_stt_node_fallback.py`, `test_stt_fallback.py` и `test_stt_node_router.py` перенесены в `test/unit/stt/`; `test_tts_node.py` и `test_command_node.py` удалены как мёртвые (времён CoquiTTS и `classify_intent`), живое из них — `test/unit/tts/test_synthesis_submit_refusal.py` и `test/unit/node/test_command_node.py`. **Четвёртая часть:** `test_led_node.py` (41 проверка на настоящем `rclpy`; два падения — гниль теста: ждал `off()` на старте узла, а узел начинает с `trace()`) переписан на общие заглушки — `test/unit/node/test_led_ring_usb_and_modes.py`, 43 проверки с точными командами USB вместо «что-то отправлено»; 14 мутаций `led_node.py` ловятся все. Проверки стадий хода и тишины не переносил: они уже есть в `test/unit/node/test_issue_3107_led_node_state_topic.py` и `test/unit/core/test_ring_reflex.py`. Корень `test/` пуст, запрет сбора (`collect_ignore_glob`) из `conftest.py` снят: срез 4 закрыт.

---

## 5. `.github/workflows/**`

Измерено: 32 workflow в дереве, все запускались в декабре. GitHub помнит ещё два, которых в дереве нет: `G-Agent-Mode-Tests.yml` (последний прогон 15.08.2026) и `L-Build-On-Branch-Push.yml` (22.08.2026) — выключить в настройках репозитория. **Исполнено 21.12:** оба выключены (`gh workflow disable`, состояние `disabled_manually`). Хозяин раздела — Боцман.

| Что | Чем доказано | Когда |
|---|---|---|
| `python-version: '3.10'  # ROS Humble uses Python 3.10` — `G-Lint Code.yml:63,170,688,736`, `G-CC-Ref-Remote-Verify.yml:53` | по коду. В `G-Lint Code` на Python 3.10 идут четыре задачи: «Python Code Quality», «Offline Unit Tests», «Offline Unit Tests — tests/unit 1–4», «Repo Guards (lint)». Python робота на Lyrical — 3.14 | при переключении: 3.14. До него код ветки обязан жить на обоих **Исполнено:** #6810 (офлайн-тесты на CPython 3.14.11 — зелёные) |
| `runs-on: ubuntu-22.04` — девять задач в восьми workflow: `G-Bridge-Protocol-Drift`, `G-Check-Container-Status-Tests`, `G-Dialog-Core-Package`, `G-Dialog-Core-Pin-Guard`, `G-PR-Contract-Drift-Bot`, `G-Run Tests` ×2, `G-TTS-Provider-Tests`, `G-WebXR-gltf-verify` | по коду | при переключении: образ CI Lyrical или `ubuntu-24.04` **Исполнено:** #6814 (`ubuntu-24.04`; задаче проверки контейнеров — свой Python, системный на 24.04 под PEP 668) |
| `G-Dialog-Core-Package.yml:12` — «3.10 — Python робота (ROS Humble)» в матрице | по коду | добавить 3.14, 3.10 снять после переключения — Баюн **Исполнено:** #6853 — workflow удалён целиком: тесты копии ядра гоняет CI ядра (3.10–3.14), `tests/unit/dialog` на пине — Offline Unit Tests (3.14) |
| `B-Build CI Image.yml:6-15` — правила тегов «пока develop и main на Humble» | по коду: в файле написано «пересмотреть» | при слиянии ветки в develop **Исполнено:** #6809 — источник `develop`, теги те же; первая сборка из `develop` 21.12 (50904343885) — smoke-тест прошёл |
| Имена задач и ссылки «Unit Tests (ROS2 Humble)» в комментариях `G-Dialog-Core-Package`, `G-Dialog-Core-Pin-Guard`, `G-PR-Contract-Drift-Bot`, `G-TTS-Provider-Tests`, `G-Run Tests.yml:872` | по коду: задача уже называется «Unit Tests (ROS2 Lyrical)» | поправить текст **Исполнено:** `G-Dialog-Core-Package`, `G-Dialog-Core-Pin-Guard` — #6828; в `G-TTS-Provider-Tests` строки уже нет; `G-PR-Contract-Drift-Bot:7` и `G-Run Tests` («до 13.12.2026 … внутри Unit Tests (ROS2 Humble)») — история, оставлены |
| `L-Deploy and Verify.yml:190,217` — образы `*-humble-latest`, `voice-resources-humble-local` в комментариях | по коду | поправить текст **Оставлено (Боцман):** это записи инцидентов #1379 и #4653 — имена образов тех дней; переписать — исказить историю |
| `L-Build Single Service.yml` — ветка образа `apriltag` | см. §3.2 **Исполнено:** #6566 | вместе с Dockerfile |

---

## 6. `src/**`

2760 файлов, 22 пакета.

### 6.1. Дубли

| Что | Чем доказано | Вопрос хозяину |
|---|---|---|
| **Копия ядра диалога.** `src/rob_box_core` (108 файлов из 108 равны пину), `rob_box_dialog` (369 из 373), `rob_box_dialog_host` (32 из 33), `rob_box_harness` (96 из 99), `rob_box_llm` (52 из 52), `rob_box_music` (136 из 138). Итого **793 из 803** файлов ядра `v0.7.187` лежат в проекте байт в байт; 9 расходятся, один есть только в ядре, один — только в проекте | измерено. Образы Sound и Vision ставят ядро пином (`rob-box-dialog-core @ git+…@v0.7.187` в пяти Dockerfile); `rob_box_dialog`, `rob_box_dialog_host`, `rob_box_harness`, `rob_box_llm`, `rob_box_music` не копирует ни один Dockerfile. По коду: `src/rob_box_core` копируют `docker/main/perception/Dockerfile:169` и `docker/main/teleop/Dockerfile:58`, а пина в Dockerfile Main нет — в образах Main ядро берётся из копии. `G-Lint Code.yml:710` перед частью тестов копии стирает | Баюн: нужна ли копия после переключения; если да — кто сверяет её с пином (девять расхождений уже есть) и почему Main берёт ядро не тем путём, что Sound **Исполнено:** копия не нужна (план — #4932, 21.12): #6853 — CI копии (`G-Dialog-Core-Package`, `G-TTS-Provider-Tests`, `packaging/dialog-core`) снят; #6858 — `src/rob_box_{dialog,dialog_host,harness,llm,music}` удалены (697 файлов), читатели — на пакет пина; подъём пина — только 5 Dockerfile (#6861). `src/rob_box_core` — шаг 5 #4932: образы Main на пин, с Мотором |
| 19 файлов `src/rob_box_core/rob_box_core/dialog_msgs/*.msg` = `src/rob_box_dialog_msgs/msg/*.msg` | один blob | Баюн: копия сообщений в ядре — заглушка для тестов без ROS; сверку держит тест? **Ответ:** да — `src/rob_box_core/test/test_dialog_msgs_mirror_0167.py` (тест ядра; в монорепо — пока жива копия `src/rob_box_core`, шаг 5 #4932) |
| `src/rob_box_dialog/rob_box_dialog/waypoint_names.py` = `src/rob_box_mcp_tools/rob_box_mcp_tools/waypoint_names.py` | один blob | Баюн: один источник **Ответ:** два файла по границе ADR-0167 (ядро не импортирует `rob_box_mcp_tools`); байт в байт держит `src/rob_box_mcp_tools/test/test_waypoint_names_core_copy_6159.py`, с #6858 — против файла пакета пина |
| `assets/logo.svg` = `src/rob_box_quest/webxr_client/public/logo.svg` | один blob | оставить: сборке клиента нужен свой файл |

### 6.2. Обходы поведения Humble — перепроверить на Lyrical

Измерено: 34 строки в 28 файлах `src/` (без тестов и набора данных) называют Humble причиной своего кода. Каждая — вопрос «нужен ли обход на Lyrical» (Nav2 1.5, rclpy, rtabmap_ros, cv_bridge). Удалять без проверки на стенде нельзя.

| Где | Что написано |
|---|---|
| `src/rob_box_description/urdf/rob_box_ros2_control.xacro:26` | <!-- ResourceManager (JointSaturationLimiter по min/max командного интерфейса), на Humble он был справочным.       --> |
| `src/rob_box_llm/rob_box_llm/stt_providers/minimax_provider.py:229` | stub exception, which broke PR #2369's Unit Tests (ROS2 Humble) job. |
| `src/rob_box_mcp_tools/rob_box_mcp_tools/core/action_outcome.py:48` | #: Цель сняла следующая цель Nav2 (#5632): вторая команда поверх поездки или цель с карты мостика. Nav2 Humble |
| `src/rob_box_mcp_tools/rob_box_mcp_tools/core/action_outcome.py:170` | Nav2 Humble закрывает цель как SUCCEEDED, когда её ``follow_path`` отменили извне: узел дерева поведения на |
| `src/rob_box_mcp_tools/rob_box_mcp_tools/mcp_server.py:1598` | #: rclpy Humble называет снятого на ходу клиента действия иначе, чем подписку: не ``InvalidHandle``, а ``RCLError`` из |
| `src/rob_box_mcp_tools/rob_box_mcp_tools/mcp_server.py:1622` | под сообщение такой подписки; к ``take`` она помечена на уничтожение, и rclpy Humble бросает ``InvalidHandle`` |
| `src/rob_box_mcp_tools/rob_box_mcp_tools/tools/approach.py:308` | клиент снимался из потока тула, пока исполнитель mcp_server в другом потоке ждал его статус, и rclpy Humble ронял |
| `src/rob_box_mcp_tools/rob_box_mcp_tools/tools/nav_behaviors.py:126` | тула, пока исполнитель mcp_server ждал его статус в другом потоке, — rclpy Humble ронял исполнитель («action client |
| `src/rob_box_mcp_tools/rob_box_mcp_tools/tools/navigation.py:70` | # #4435: «сирота» FollowPath. Nav2 Humble ``BtActionNode`` при таймауте подтверждения цели |
| `src/rob_box_mcp_tools/rob_box_mcp_tools/tools/navigation.py:299` | Nav2 Humble завершает прежнюю статусом ABORTED. Для прежнего вызова тула это не отказ навигации, а вытеснение. |
| `src/rob_box_perception/rob_box_perception/battery_state_node.py:5` | Broadcaster-а батареи в ros2_controllers (Humble) нет: напряжение приходит |
| `src/rob_box_perception/rob_box_perception/rtabmap_pose_covariance.py:18` | * Пустая ковариация в статистике - другая ветка: CoreWrapper (rtabmap_ros 0.23.13-humble, |
| `src/rob_box_perception/rob_box_perception/rtabmap_pose_covariance.py:25` | perception-humble-dev-f38fc04): маргиналы посчитаны, но направление ненаблюдаемо. |
| `src/rob_box_perception/rob_box_perception/rtabmap_pose_covariance.py:34` | по 0.23.13-humble, бинарь на роботе - 0.24.5 (замер ``rtabmap --version``). |
| `src/rob_box_quest/rob_box_quest/nav2_goal.py:26` | сирот, ``stop_navigation``), Nav2 Humble тоже закрывает успехом — узел дерева |
| `src/rob_box_quest/rob_box_quest/streams/camera.py:9` | Почему без cv_bridge: ros-humble-cv-bridge собран под numpy 1.x, а в образе |
| `src/rob_box_sim/config/nav2/controller_mppi.yaml:1` | # Контроллер MPPI (nav2_mppi_controller, Humble) для сравнения в симе, шаг 6. |
| `src/rob_box_sim/config/nav2/controller_rpp.yaml:2` | # Humble) для сравнения в симе, шаг 6. Лимиты те же, что у DWB робота |
| `src/rob_box_sim/config/nav2/planner_smac.yaml:1` | # Планировщик Smac 2D (nav2_smac_planner, Humble) для сравнения в симе, шаг 6: |
| `src/rob_box_sim/rob_box_sim/corner_backup.py:11` | В дерево NavigateToPose эта формула не вшивается. Humble Nav2 1.1.20 / |
| `src/rob_box_sim/rob_box_sim/nav_bench.py:309` | # amcl нет (локализация — rtabmap); Humble ждёт localizer всегда, отдаём ему тот же bt_navigator |
| `src/rob_box_sim/rob_box_sim/speed_zones.py:5` | (Humble 1.1.20): слой local_costmap читает маску (``nav_msgs/OccupancyGrid`` в кадре ``map``) |
| `src/rob_box_supervisor/rob_box_supervisor/arbiter_node.py:537` | # QoS: RELIABLE + VOLATILE, не latched. twist_mux (ros-humble-twist-mux) |
| `src/rob_box_supervisor/rob_box_supervisor/arbiter_proxy.py:7` | в Humble нет ни ожидания, ни аргумента ``timeout``, ветка ``TypeError`` звала ``result()`` и получала ``None``. |
| `src/rob_box_telegram/rob_box_telegram/handlers/commands.py:284` | compressedDepth format (ROS 2 Humble): 12-byte header |
| `src/rob_box_telegram/rob_box_telegram/voice_transcode.py:15` | ffmpeg (есть в образе ``rob_box_base:ros2-zenoh-humble``) — единственный |
| `src/rob_box_teleop/rob_box_teleop/backup_costmap_tick.py:9` | Humble ``BackUp`` наследует ``DriveOnHeading``, но CMake собирает его в свой |
| `src/rob_box_teleop/rob_box_teleop/costmap_frame.py:4` | по контуру footprint (Humble ``drive_on_heading.hpp``). Карта публикуется |
| `src/rob_box_teleop/rob_box_teleop/stuck_against.py:5` | Humble ``SimpleProgressChecker`` считает прогрессом любое смещение центра |
| `src/rob_box_teleop/rob_box_teleop/turn_in_place.py:16` | узел дерева не получал скан, а штатный `Spin` Humble читал угол до его появления на доске. Её |
| `src/rob_box_teleop/rob_box_teleop/yaw_at_goal.py:77` | # Как SimpleGoalChecker (Humble): stateful, цель принята только если ¦dyaw¦ ≤ допуск. |
| `src/rob_box_voice/rob_box_voice/audio_playback_manager.py:14` | # ``sounddevice`` опционален для CI (issue #1133: Unit Tests ROS2 Humble |
| `src/rob_box_voice/rob_box_voice/speaker_id_node.py:1239` | # и tts_node (volume_db и др.): валидирующий Humble-колбэк, тело |
| `src/rob_box_voice/rob_box_voice/speaker_id_node.py:2230` | Humble даёт только ``add_on_set_parameters_callback`` — валидирующий |

**Исполнено (nav2-часть, #6821, Кузнец 21.12):** сверено с исходниками Nav2 1.5.4 (`c98a7dba`), поправлены пояснения в `action_outcome.py:48,170`, `navigation.py` (#4435, вытеснение), `stuck_against.py:5`, `turn_in_place.py:16`, `yaw_at_goal.py:77`, `corner_backup.py:11`, а также `nav2_params.yaml` и оба дерева (§3.1). Причина осталась — «Humble и 1.5.4»; ушла — кандидат §12.2 у места. Также `backup_costmap_tick.py:9`, `costmap_frame.py:4` (§13). Не тронуты: `nav_bench.py`, `speed_zones.py` (уже «1.5.4, как и в Humble»), `would_spin_on_stall.cpp` (правка пересобрала бы образ).

### 6.3. Пакеты без образа

| Пакет | Чем доказано | Вердикт |
|---|---|---|
| `src/rob_box_bringup` (11 файлов, `package.xml` — 15.05.2026) | измерено: ни один Dockerfile и ни один workflow пакет не называют; упоминание в коде одно — `scripts/lint/seam_allowlist.json` | решение владельца 05.11.2026 — оставить. На Lyrical пакет никто не собирал: при уборке проверить сборку или вернуть вопрос владельцу |
| `src/robot_sensor_hub_msg` (6 файлов, `package.xml` — 11.10.2025) | измерено: Dockerfile не копирует; имя читают два workflow, `scripts/testing/test_sensor_hub.py`, `rob_box_mcp_tools/topic_publish.py` | решение владельца 05.11.2026 — оставить; сборку под Lyrical не проверял |

### 6.4. Что робот говорит о себе

`src/rob_box_voice/dataset/robbox_voice_20251012_213913_qa.json:196` и `…_sentences.txt:124-125`: «Я работаю на ROS2 Humble с Ubuntu 24.04 ARM64». По коду: набор данных голоса от 12.10.2025; читает ли его что-то на роботе, не проверял. Баюн: если набор попадает в ответы — поправить при переключении. **Исполнено:** #6820 — набор обучения своего голоса (`dataset/`, `training/`) роботом не читался и удалён.

---

## 7. `docs/**`

663 файла. Измерено: Humble упоминают 96 документов в `docs/` (389 строк) и ещё 32 вне его.

| Каталог | Документов со следами | Строк | Что делать |
|---|---|---|---|
| `docs/adr`, `docs/plans`, `docs/research`, `docs/reports`, `docs/analysis`, `docs/fixes`, `docs/design`, `docs/dialog` | 60 | 213 | история, задним числом не правится (ADR-0163); гард путей эти каталоги не проверяет |
| `docs/architecture` | 7 | 49 | живые описания: сверить версии (Nav2 1.1 → 1.5, rmw_zenoh 0.1 → 0.10, Python 3.10 → 3.14) — Штурман |
| `docs/development` | 7 | 37 | руководства разработчика: команды сборки и окружение — Боцман |
| `docs/guides` | 10 | 26 | руководства оператора: команды `source /opt/ros/humble/…` — хозяин темы |
| `docs/runbooks` | 5 | 16 | порядок работ на роботе; править в первую очередь, до переключения — хозяин runbook |
| `docs/deployment`, `docs/e2e`, `docs/process`, `docs/packages`, `docs/README` | 7 | 48 | сверить при переключении |
| вне `docs/`: `src/` (11 документов, из них 5 в `src/rob_box_voice/docs`), `docker/` (7), `scripts/`, `tools/`, `.agents/` (по 2) | 24 | 53 | хозяева разделов |
| корень: `README.md`, `CONTEXT.md` | 2 | 4 | точка входа: править в день переключения — Штурман |
| `.planning/phases/05-lyrical-migration` | 6 | 244 | см. §2 |

Имена и строки — тем же регулярным выражением: `git grep -n -i -E 'humble|python3\.10|jammy|22\.04' -- docs '*.md'`.

---

## 8. Прочее

| Что | Чем доказано | Вердикт |
|---|---|---|
| `.vscode/settings.json` — пути `/opt/ros/humble/lib/python3.10/…` (5 строк), пояснение в `.gitignore:55` | по коду. Решение владельца 05.11.2026: оставить, если настройки общие и нужные | поправить пути на `/opt/ros/lyrical/lib/python3.14/…` при переключении |
| Образцы в тестах: 97 файлов, 295 строк с `humble` (`tests/unit/scripts` — 71 строка, `tests/unit/docker` — 69, `scripts/deploy/tests` — 48, `scripts/ci/tests` — 17) | измерено | теги вида `nav2-humble-dev-abc` — данные образца, работу не ломают; менять при переключении вместе с кодом, который их разбирает. Отдельно — `ROS_DISTRO: humble` в окружении тестов `tests/unit/docker/test_rtabmap_*`, `test_main_scripts_use_sim_time.py`: проверить, что тест не прячет зависимость от дистрибутива |
| `evidence/**` — 4 файла со следами Humble | по коду | свидетельства прошлых прогонов, не правятся |
| `host/chuangong/chuangong/stage.py:109`, `:363` — пример тега `name-humble-TAG`, пояснение про `ros2` в PATH | по коду; второе после #6392 и #6420 неверно | поправить текст — Боцман |

---

## 9. Чего в описи нет

- **Запуском не проверено ничего.** «Никто не читает» значит «имя не найдено в текстах репозитория». Скрипт оператора, который зовут руками по памяти, в такую опись попадает как мёртвый.
- **Конфиги, читаемые каталогом** (`docker/*/config/**`, сцены, образцы) разобраны выборочно: файл в смонтированном каталоге может не читать ни один узел, и поиском по имени это не видно. **Срез 2:** `docker/*/config/**` разобран целиком — §14; сцены и образцы тестов — нет.
- **Одинаковые имена в двух каталогах** поиск не различает: `led_node.yaml` и `sound_node.yaml` сперва вышли «никто не читает», хотя файл запуска называет их по имени. Из-за этого в §3.2 попали только файлы, чьи имена я проверил отдельным поиском.
- **Содержимое документов** не читал: счёт строк со словом Humble не отличает устаревшую команду от рассказа об истории. **Срез 2:** в живых документах команды отделены от рассказа — §16; сами документы по смыслу по-прежнему не читал.
- **Штатное в Lyrical вместо нашего** (Zenoh, сервер следования, монитор столкновений) — отдельные задачи A, C1, C2; здесь их нет.
- **`tools/`, `host/`, `tests/`, `sound_pack/`** как разделы не разбирались — только следы Humble. **Срез 2:** §18.
- **Размер истории git** не мерил.

## 10. Порядок, если опись принята

1. До переключения робота: рабочие строки из §4.1 (голос, музыка и стенд влиты: #6437, #6457), команды в runbook и руководствах — список по строкам в §16; `scripts/hil/turns/planwatch.py` под сообщения Nav2 1.5 (§13).
2. В день переключения: умолчания `humble` в скриптах (§4.1), CI на Python 3.14 (§5), `.env.example`, точка входа документации.
3. После первого запуска на Lyrical: `docker/base/vendor` (22 МБ), патчи Nav2 по трём кучкам из §12.1 и их тесты, `.planning/`, мёртвое из §3.2, §4.2 и §14, копии конфигов из §15, перенос консоли из §19 — каждый хозяин своим PR. Мёртвый блок `qos.publication` и его сторож (§20, #6441) от Lyrical не зависят — их можно и раньше.
4. По мере проверки на стенде: обходы из §6.2 и §12.2, по одному; копии правил Nav2 из §13 — перечитать и сверить с записями стенда.
5. Отдельным решением владельца: копия ядра в `src/` (§6.1), `rob_box_bringup`, `.vscode`.
6. Уже решено владельцем 05.11.2026 и не исполнено: шаги 6 и 7 плана ADR-0166 (§17).

---

## 11. Второй срез: чем мерил и что поправили хозяева

Заказ Штурмана (доска KEK, 20.12.2026 00:20Z, пять пунктов) и ответы хозяев разделов на первый срез. Удалений по-прежнему нет.

**Чем мерил сверх §1:**

- **Исходники Nav2 двух версий:** тег `1.1.20` (коммит `a097086`, тот же, что закреплён в образе Humble) и тег `1.5.4`. Суммы sha256, записанные в шапках тестов-копий (`oscillation.cpp` — `0cc39942…`, `prefer_forward.cpp` — `7348db2b…`), совпали с файлами тега 1.1.20 при концах строк LF — значит, сравнение идёт с тем же текстом, с которого копии писали.
- **BehaviorTree.CPP:** теги `3.8.7` (пакет Humble) и `4.11.2` (пакет `ros-lyrical-behaviortree-cpp` в образе ветки).
- **Патчи:** `git apply --check` каждого патча отдельно на чистое дерево 1.1.20 и 1.5.4.
- **Сообщения:** определение `dwb_msgs/msg/Trajectory2D` прочитано в образе Lyrical (`ros-lyrical-dwb-msgs` 1.5.4), отказ `planwatch.py` воспроизведён там же.
- **Конфиги:** монтирования каталогов разобраны из 20 compose-файлов, путь файла в контейнере ищется во всех текстах; пары «конфиг compose — конфиг пакета» сравнены как разобранный YAML.
- **Документы:** строка со следом Humble отнесена к команде (блок кода), коду в строке или рассказу.

**Ответы хозяев на первый срез:**

| Кто | Что сказал | Где учтено |
|---|---|---|
| Штурман | строка про `fortress_gpu_lidar_clamp.patch` устарела; патчи Nav2 — три кучки; раздел «обходы, которые Nav2 1.5 закрывает штатно»; тесты-копии правил 1.1.20 — перечитать; `.planning/` и `docs/plans/lyrical-migration-plan.md` — согласен, сделает сам после запуска | §3.1, §12, §13 |
| Мотор | свои строки подтвердил: `docker/base/vendor`, `cyclonedds.xml` на Main, `docker/main/scripts/build_base_images.sh` — удалить после переключения; `setup_can0.sh` — устаревший дубль, скрипты питания — перенести | §3.2 |
| Сокол | свои строки подтвердил; `oakd_apriltag_only.launch.py` — отладочный, удалить; обход `ceiling_tag_feed.py:6` живой, проверяется только на настоящей потолочной камере | §3.2, §6.2 |
| Шкипер | раздел консоли площадки, семь строк | §19 |

**Поправка к моему же сообщению на доске (00:26Z):** команд со следами Humble в живых документах 139 в **43** файлах, а не в 46 — число файлов тогда назвал на глаз.

---

## 12. Nav2 1.1 → 1.5: патчи и обходы

Хозяин раздела — Штурман (Кузнец, если вернётся). Классификация патчей — его: таблица в эпике, https://github.com/krikz/rob_box_project/issues/6302#issuecomment-7877088853 . Мой вклад — проверка `git apply` и список того, что 1.5 умеет штатно, по исходникам.

### 12.1. Патчи — три кучки

| Патч | Кучка (Штурман) | `git apply --check` на чистое 1.5.4 | Что делать |
|---|---|---|---|
| `controller_goal_tf_fail.patch`, `controller_goal_tf_epoch.patch` | Nav2 1.5 делает это сам | не прикладываются (`controller_server.cpp` вырос с 681 до 960 строк). `…epoch` не прикладывается и к чистому 1.1.20: он идёт поверх `…fail` | удалить вместе с тестами после первого запуска  **Исполнено:** #6816 — оба патча удалены (копии — в ветке `rollback/humble-2026-12-20`); тест `test_controller_goal_tf_fail.py` остаётся: он про 1.5.4 (отказ TF закрыт штатно), а не про патч; подсказка `build_nav2_goal_check.sh` — на ветку отката |
| `behavior_costmap_freshness.patch`, `controller_progress_abort.patch`, `controller_stuck_against.patch`, `costmap_publish_on_clear.patch`, `navfn_refuse_unknown_tail.patch` | 1.5 этого не делает | не прикладываются | судьбу решает опыт на стенде; перенос на 1.5.4 лежит черновиком #6411  **Исполнено:** #6411 — все шесть патчей (с `navfn_gradient_origin`) перенесены на 1.5.4 и накладываются в образе (`docker/main/nav2/Dockerfile`, `NAV2_PATCH_SET`), тесты патчей зелёные; #6571 — отказ NavFn кодом 208. Отметил Кузнец 21.12. **22.12:** `navfn_refuse_unknown_tail` снят — #6852 (на 1.5.4 не срабатывал: сим 0 из 1162 путей, робот 48 ч — 0 отказов; цель за стеной снимает сторож продвижения #6803, стенд №7 — 169 с) |
| `navfn_gradient_origin.patch` | 1.5 этого не делает | **прикладывается как есть** | то же; переносить текст не нужно |
| `bond_heartbeat_period.patch` | заменён параметром | удалён в ветке | — |
| `scripts/hil/diagnostics/nav2_goal_check.patch`, `nav2_pathcalc_snapshot.patch` | диагностика стенда под 1.1.20 | не прикладываются | с #6457 сборки `build_nav2_goal_check.sh` и `build_nav2_pathcalc_snapshot.sh` на Lyrical отказываются работать (выход 2). После переключения: перенести или удалить вместе с `nav2_goal_check.compose.yaml`, `nav2_pathcalc.compose.yaml`, `run_depot_pathcalc.sh` **Исполнено:** #6837 — оба набора удалены (`goal_check` целиком, `pathcalc` по слову Кузнеца), режим пробы из `run_m1_repeat.sh` и `hil.sh` убран (Штурман) |

Контроль способа: на чистое 1.1.20 прикладываются все патчи, кроме двух, которые идут вторыми в своей цепочке (`controller_goal_tf_epoch`, `nav2_goal_check`).

### 12.2. Обходы, которые Nav2 1.5 закрывает штатно

Кандидаты. Каждый — только после проверки на стенде; до неё код не трогать.

| Наш обход | Что появилось в 1.5 | Чем доказано | Откуда |
|---|---|---|---|
| Узел дерева `TurnSpin` в `would_spin_on_stall.cpp` (`src/rob_box_teleop`, пояснение в `turn_in_place.py:16`) | штатный `Spin` читает `spin_dist` на каждом старте и имеет `is_recovery="false"`; в Humble читал в конструкторе — ради этого узел и писали | по коду 1.5.4 | Штурман. **Исполнено:** #6845 (Кузнец) — оба дерева на штатном `Spin is_recovery="false"`, класс `TurnSpin` снят; сим 20.12 и 21.12 — развороты те же; стенд HIL №7 (22.12) — развороты 4/4, тупик 6/6 |
| `ControllerHalt` в `src/rob_box_mcp_tools/rob_box_mcp_tools/tools/navigation.py` (#4435, «сирота» FollowPath) | `BtActionNode::halt()` сам дожидается ответа на цель и отменяет её | по коду 1.5.4 | Штурман. **Стенд HIL №8 (22.12, Кузнец):** `default_server_timeout` 10 мс — 11 таймаутов подтверждения на трёх целях, каждый раз дерево отменяет все цели, `controller_server` встаёт, сирот 0 (#6302, комментарий 7944731564). **Исполнено (часть):** второй круг гашения («позднее подтверждение» Humble, +1 с к каждому неуспеху) снят — PR этой ветки. Сам `ControllerHalt` остаётся общим «стоп контроллера» пяти тулов поездки (navigation, approach, follow, find_person, face_group); снять целиком — с их хозяевами |
| `general_goal_checker.stateful: false` в `nav2_params.yaml` — компромисс | параметр `xy_goal_tolerance_buffer` у проверки цели | по коду 1.5.4 | Штурман. **Стенд HIL №8 (22.12, Кузнец): выгоды нет — обход оставить.** `stateful: true` + буфер 0,10 против `stateful: false`, 5 сцен × 3: время, ошибка и время у цели те же; у буфера 14/15 (отказ back_in_3: разворот у цели в тупике до стопа защиты), без него 15/15 |
| Формула отъезда вне дерева: `src/rob_box_sim/rob_box_sim/corner_backup.py:11` и `tests/unit/docker/test_recovery_backup_escape.py:14` — «BT.CPP v3 не знает узел `Script`» | в BehaviorTree.CPP 4.11.2 узел `Script` есть (`include/behaviortree_cpp/actions/script_node.h`, зарегистрирован в фабрике); в 3.8.7 его нет | измерено по двум тегам | Зуб |
| Отъезд «`BackUp`, а при отказе проверки столкновения — `DriveOnHeading` вперёд» (`navigate_to_pose_w_replanning.xml`) | у `BackUp`, `DriveOnHeading` и `Spin` новый порт `disable_collision_checks` (по умолчанию `false`); у результата — код и текст ошибки (`COLLISION_AHEAD`, `TIMEOUT`, `TF_ERROR`) | по коду 1.5.4: порты узлов дерева в `back_up_action.hpp`, `drive_on_heading_action.hpp`, `spin_action.hpp`; коды — в `drive_on_heading.hpp`, `spin.cpp` | Зуб |
| Замечание в `scripts/hil/turns/planwatch.py:12` — «точка в 5 см от запретной клетки для `IsPathValid` годна» | сервис проверки пути получил ручки `max_cost` (254), `consider_unknown_as_obstacle`, `layer_name`, `footprint`, `max_lookahead_distance`; узел дерева теперь `ValidatePath` с теми же портами | по коду 1.5.4 (`nav2_msgs/srv/IsPathValid.srv`, `is_path_valid_service.hpp`) | Зуб |

Новое в 1.5 без пары среди наших обходов, но по теме: `controller_server` бросает исключения по видам (`NoValidControl`, `FailedToMakeProgress`, `PatienceExceeded`, `InvalidPath`, `ControllerTFError`) и отдаёт код ошибки в результат действия (`controller_server.cpp:550-606`); в дереве — условия `WouldAControllerRecoveryHelp`, `WouldAPlannerRecoveryHelp`, `AreErrorCodesPresent`. В 1.1.20 этих условий нет.

**Проверено по коду: причина обхода осталась и в 1.5.4** — обход оставить, слово «Humble» в пояснении поправить:

| Обход | Что в 1.5.4 |
|---|---|
| Сверка прибытия (#5741): `rob_box_mcp_tools/core/action_outcome.py:170`, `rob_box_quest/nav2_goal.py:26` — Nav2 закрывает успехом цель, чей `follow_path` отменили извне | `FollowPathAction::on_cancelled()` по-прежнему возвращает `SUCCESS` (`nav2_behavior_tree/plugins/action/follow_path_action.cpp`), как и умолчание `BtActionNode::on_cancelled()` |
| Признак «упёрся» (#5003): `rob_box_teleop/stuck_against.py:5` — `SimpleProgressChecker` считает прогрессом любое смещение центра | правило то же: радиус и время, умолчания 0,5 м и 10 с (`simple_progress_checker.cpp`) |
| Вес `PreferForward` и снятие запрета `Oscillation` по времени (#4475) в `nav2_params.yaml` | правила те же, см. §13 |

Здесь же, как отдельные задачи: штатный сервер следования против `follow_person.xml` (C1, Сокол), монитор столкновений против `proximity_guard` (C2, Сокол — решено: при переходе сторож не трогаем), штатный Zenoh (A, Шкипер).

### 12.3. Оверлеи сима с ключами Nav2 1.1

`src/rob_box_sim/config/nav2/` — оверлеи сравнения контроллеров в симе (в шапках — «Humble», см. §6.2). Измерено поиском имени ключа в исходниках плагина двух версий:

| Оверлей | Ключей | Не объявлены в 1.5.4 (в 1.1.20 были) |
|---|---|---|
| `controller_rpp.yaml` | 26 | `FollowPath.use_interpolation` (параметра больше нет), `FollowPath.transform_tolerance` (обработка пути ушла из плагина в `controller_server`) |
| `controller_mppi.yaml` | 63 | `FollowPath.PathAngleCritic.forward_preference` (у критика параметра нет), `FollowPath.transform_tolerance` |
| `planner_smac.yaml` | 14 | — |

Необъявленный ключ узел молча не читает: оверлей грузится, а настройка не действует. Запуском не проверял. Рядом — карточка #6441 (мёртвые правила `qos.publication`, §20). Хозяин оверлеев — Штурман.

**Исполнено:** #6467 — оверлеи переписаны под 1.5.4 (`max_linear_vel` вместо `desired_linear_vel`, `mode` у `PathAngleCritic`, модель движения плагином), страж `tests/unit/docker/test_sim_nav2_overlays.py` сверяет каждый ключ с объявлениями плагина 1.5.4; шапки уже без «Humble». Отметил Кузнец 21.12.

---

## 13. Копии правил Nav2 1.1.20: что перечитать на 1.5.4

Список «что перечитать», не «что удалить». В проекте 30 файлов называют файл исходников Nav2 по имени; ниже — те, что держат копию правила или опираются на текст журнала, имя темы, тип сообщения. Сравнение — по исходникам двух тегов (§11); «то же» значит, что функция совпадает с точностью до способа читать параметры и типа позы (`Pose2D` → `Pose`). На стенде Lyrical не проверено ничего из таблицы. Хозяин — Штурман.

| Файлы проекта | Что копируют или на что опираются | В 1.5.4 | Чем доказано |
|---|---|---|---|
| `scripts/hil/turns/planwatch.py` | (а) позы траектории из `/evaluation`: `end.x, end.y, end.theta` (строки 391, 407); (б) счёт повторов узла дерева по имени `IsPathValid` (строка 510) | **сломано.** (а) `dwb_msgs/msg/Trajectory2D.poses` — `geometry_msgs/Pose[]`, было `Pose2D[]`: `Watch._tick_record` бросает `AttributeError: 'Pose' object has no attribute 'x'`. Срабатывает только с ключом `--eval` и только при событии `EVALDUMP`, в `finish()` — файл `eval_event_N.jsonl` не пишется. (б) узел зовётся `ValidatePath` (дерево ветки уже переведено): счётчик `valid_ticks` останется нулём | измерено в образе Lyrical; по коду |
| `tests/unit/docker/test_recovery_order.py` | `RecoveryNode`, `RoundRobin` (`nav2_behavior_tree/plugins/control`); `Sequence`, `Fallback`, `ReactiveFallback`, `ControlNode::haltChild` из BehaviorTree.CPP 3.8.7 | **изменилось.** `RecoveryNode`: `number_of_retries` читается на каждом тике (было в конструкторе); при успехе первого ребёнка останавливается и второй (`haltChild(1)`); появился статус `SKIPPED`. `RoundRobin`: новый порт `wrap_around`, по умолчанию `false` — при отказе последнего ребёнка узел больше не переходит к первому в том же тике, а возвращает `FAILURE`; успех ребёнка сдвигает место в круге, как и раньше. Запись «круга» 12.12.2026 (`BRANCH_ROUND_ROBIN`) разойдётся с 1.5 только там, где отказывал последний ребёнок. BT.CPP 4.11.2: для `SUCCESS` / `FAILURE` / `RUNNING` правила трёх узлов те же, добавлен `SKIPPED`; `haltChild` по-прежнему останавливает только ребёнка в `RUNNING` | по коду, оба тега |
| `tests/unit/docker/test_oscillation_yaw_reverse.py`, `test_oscillation_reset_time.py` | `OscillationCritic` (`dwb_critics/src/oscillation.cpp`): флаги смены знака, снятие по расстоянию, углу, времени | **изменилось одно:** снятие по углу считает кратчайшую разность курсов (`angles::shortest_angular_distance`), а не разность `theta`; копии в тестах вычитают напрямую (`abs(pose[2] - prev[2])`) и разойдутся с Nav2 на шве ±π. Флаги, порядок `debrief`, умолчания (0,05 м; 0,2 рад; −1 с; `x_only_threshold` 0,05) — те же | по коду; sha256 файла 1.1.20 совпал с шапкой теста |
| `scripts/hil/repeat/m1_topics.py` | тема `/evaluation`, тип `dwb_msgs/msg/LocalPlanEvaluation`, `publish_evaluation` по умолчанию `true`; строки защёлки `RotateToGoal` в `/rosout` | тема, умолчание и строки (`Nonrotation command near goal.`, `Not slowing down near goal.`) те же; тип по имени тот же, внутри сменился тип поз (см. `planwatch.py`). **Правило `RotateToGoal` изменилось:** в окно цели критик входит, когда и расстояние ≤ `xy_goal_tolerance`, и остаток пути ≤ нового `path_length_tolerance` (1,0) | по коду |
| `scripts/hil/diagnostics/decode_eval_bag.py` | издатель оценок DWB (`publisher.cpp:104`) | издатель тот же (`"evaluation"`, теперь строка 85, без явной глубины очереди — была 1). Сумка, записанная на 1.1.20, типом 1.5.4 не разберётся: определение `Trajectory2D` другое | по коду; разбор старых сумок не запускал — догадка |
| `tests/unit/docker/test_dwb_prefer_forward.py` | `PreferForwardCritic` и правило выбора DWB: строго меньший итог, при равенстве — первый | то же: в `prefer_forward.cpp` изменилась только загрузка параметров (умолчания 1,0 / 0,1 / 0,2 / 10,0), `coreScoringAlgorithm` и `scoreTrajectory` отличаются одной строкой — типом позы в заголовке | по коду; sha256 совпал |
| `scripts/hil/diagnostics/eval_stall_verdict.py`, `oscillation_eval_verdict.py`, `tests/unit/scripts/test_oscillation_eval_verdict.py`, `test_eval_stall_verdict.py` | метка отвергнутого образца (одна запись `CriticScore`, `raw_score = -1`), обрыв подсчёта при `short_circuit_trajectory_evaluation` | то же | по коду |
| `scripts/hil/nav2_loop_skips.py` | подстроки журнала: `Control loop missed`, `Planner loop missed`, `Behavior Tree tick rate … exceeded` | подходят: строка контроллера стала длиннее (`… rate of %.4f Hz. Current loop rate is %.4f Hz.`), подстроки целы | по коду |
| `src/rob_box_teleop/rob_box_teleop/stuck_against.py`, `test/test_stuck_against.py` | `SimpleProgressChecker`; «при отказе всех траекторий `controller_server` пишет нулевую команду на время `failure_tolerance`» | правило то же; исключение теперь `nav2_core::NoValidControl` (было `PlannerException`), у отказа есть код ошибки | по коду |
| `src/rob_box_teleop/rob_box_teleop/backup_costmap_tick.py`, `costmap_frame.py`, `test/test_backup_costmap_tick.py`, `tests/unit/docker/test_behavior_costmap_freshness.py` | `DriveOnHeading` и `BackUp`: проверка столкновения по local_costmap | **изменилось:** поза берётся в `local_frame`, а не в `global_frame`; команда — `TwistStamped`; предел ускорения действует всегда (ветка «пределы не заданы — едем с заданной скоростью» убрана; #6442 добавил `minimum_speed` отъезда); новый порт `disable_collision_checks`; поведение само заявляет, какая карта ему нужна. Оба теста патча красные на ветке | по коду |
| `src/rob_box_teleop/rob_box_teleop/turn_in_place.py` | «штатный `Spin` читал угол до его появления на доске» | кандидат Штурмана в §12.2. В `spin.cpp`: поза в `local_frame`, проверка столкновения по оставшемуся углу, порт `disable_collision_checks` | по коду |
| `docker/main/config/nav2/speed_zones.yaml`, `src/rob_box_sim/rob_box_sim/speed_zones.py` | «Механика (Nav2 1.1.20)»: слой `SpeedFilter` публикует предел, `controller_server` слушает | `speed_filter.cpp` вырос с 288 до 502 строк. Относительное имя темы предела теперь приводится к родительскому пространству имён — наш оверлей задаёт темы абсолютно (`/speed_limit`, `/costmap_filter_info`, `/speed_filter_mask`), его это не трогает. Новое: просмотр пути вперёд (`enable_path_lookahead`, по умолчанию выключен) | по коду |
| `tests/unit/docker/test_recovery_backup_escape.py` | порты `BackUp` по умолчанию; «BT.CPP v3 не знает `Script`» | порты те же (0,15 м; 0,025 м/с; 10 с), добавлен `disable_collision_checks`; `Script` в 4.11.2 есть (§12.2) | по коду |
| `tests/unit/docker/test_nav2_global_costmap.py`, `test_navfn_refuse_unknown_tail.py` | константы `cost_values.hpp` (255, 254, 253, 0) | те же; в файле добавлен только `enum CombinationMethod` | по коду |
| `scripts/hil/turns/planwatch.py:12` | «`IsPathValid` бракует путь только по клеткам 253 и 254» | по умолчанию то же (`max_cost` 254, неизвестная клетка считается свободной); появились ручки — §12.2 | по коду |
| `tests/unit/docker/test_dwb_plan_window.py`, `test_simple_goal_checker_stateful.py`, `src/rob_box_teleop/rob_box_teleop/yaw_at_goal.py` | окно плана DWB, `SimpleGoalChecker` | перенесены на 1.5.4 Штурманом (#6442) | — |
| `tests/unit/docker/test_nav2_bond_heartbeat.py` | период пульса bond | в 1.5 это параметр `bond_heartbeat_period`, патч снят, тест уже про параметр | по коду теста |
| Тесты патчей: `test_controller_goal_tf_fail.py`, `test_nav_progress_abort.py`, `test_stuck_against_progress.py`, `test_costmap_publish_on_clear.py`, `test_navfn_refuse_unknown_tail.py`, `test_behavior_costmap_freshness.py`, `test_nav2_abi_packaging.py`, `tests/unit/scripts/test_issue_5151_scan_drop_lag.py`, `src/rob_box_teleop/test/test_backup_costmap_tick.py` | текст патчей и Dockerfile `nav2` | красные на ветке (10 в `G: Lint Code`, 1 в `G: Run Tests`); судьба — вместе с патчами, §12.1 | прогон 50557415112 |

**Исполнено до уборки (отметил Кузнец 21.12):** `planwatch.py` — #6469 (позы `Pose`, узел `ValidatePath`); `test_oscillation_*` (кратчайшая разность курсов, модель `dwb_oscillation.py`) и `test_recovery_order.py` (шапка: записи Humble, отличия 1.5.4 — `RecoveryNode`, `RoundRobin.wrap_around`) — #6513; `yaw_at_goal.py`, `test_dwb_plan_window.py`, `test_simple_goal_checker_stateful.py` — #6442 (строка выше). `backup_costmap_tick.py` / `costmap_frame.py` — пояснения сверены с `drive_on_heading.hpp` / `back_up.hpp` 1.5.4 в #6821 (`BackUp` по-прежнему наследует `DriveOnHeading` и собирается в свою `.so`; проверка столкновения — `local_collision_checker_` в `local_frame`).

Что изменилось в файлах апстрима, на которые ссылаются остальные скрипты стенда (`scripts/nav2/scan_drop_lag.py`, `scripts/hil/video/route.py`, `scripts/hil/tests/test_pathcalc_producer.sh`): `costmap_2d_ros.cpp` 769 → 988 строк, `obstacle_layer.cpp` 766 → 886, `navfn_planner.cpp` 553 → 508, `controller_server.cpp` 681 → 960. По существу не читал — номера строк в пояснениях этих скриптов заведомо устарели.

---

## 14. Конфиги, читаемые каталогом: `docker/*/config/**`

93 файла. Каталоги монтируются целиком (`./config:/config:ro`, `../common/config:/common_config:ro`, `./config:/site_config:ro`), поэтому для каждого файла искал: путь в контейнере, путь от корня, путь от `config/`, «родитель/имя» и имя, если оно в репо одно. Измерено: у 29 файлов нет читателя в коде, compose и workflow. Разбор руками:

| Сколько | Что | Вывод |
|---|---|---|
| 15 | шесть YAML узлов голоса (файл запуска зовёт их по имени через `config_dir`), `persona.txt` (его называет `assistant.yaml`), пять панелей Grafana, `dashboards.yaml` и `datasources.yaml` (Grafana читает каталог), `targets/direct/robot.yml` (монтируется через `${ROBOT_SCRAPE_PATH:-direct}`) | живые: читаются каталогом или через соседний файл |
| 4 | два `README.md`, `.gitignore`, `secrets.yaml.example` | пояснения и образец. **Срез 3:** `secrets.yaml.example` — образец механизма, которого нет, строка ниже |
| 10 | кандидаты — ниже; к ним одиннадцатый, `acng.conf`: его «читатель» — закомментированная строка compose | |

| Что | Чем доказано | Вердикт | Хозяин |
|---|---|---|---|
| `docker/main/config/nav2/global_costmap_params.yaml` (10.11.2025), `local_costmap_params.yaml` (28.10.2025) | измерено: слово `costmap_params` в коде, compose и тестах не встречается; упоминают два документа (`docs/guides/NAV2_SETUP.md`, заметка о симе). Nav2 читает `nav2_params.yaml` | удалить и поправить `NAV2_SETUP.md` **Исполнено:** #6816 (Кузнец) | Штурман |
| `docker/main/config/monitoring/prometheus.yml`, `loki-config.yaml`, `grafana-datasources.yaml` (24.10.2025) | измерено: отдельной строкой compose Main монтирует из этого каталога только `promtail-config.yaml`; путь `/config/monitoring/…` остальных трёх не называет никто. Читает их один тест — `scripts/testing/test_monitoring_config.py:320-335`, и только на правильность YAML. Живой стек мониторинга — `docker/monitoring/config/` со своими `prometheus.yml` и `loki-config.yaml` | удалить три файла, три записи в тесте и поправить `docker/main/config/monitoring/README.md` | Боцман |
| `docker/build/config/acng.conf` (28.10.2025) | по коду: монтирование закомментировано («ВРЕМЕННО», `docker/build/docker-compose.yaml:54-55`), в `zz_robbox.conf:3` написано «наш `config/acng.conf` не подключён» | удалить вместе с закомментированной строкой **Исполнено:** #6833 | Боцман |
| `docker/sound/config/voice_assistant/event_mode.yaml.example`, `faq/README.md` (19.10.2026) | измерено: слово `event_mode` есть только в `.gitignore:118` и трёх документах; режим FAQ мероприятия (`docs/plans/2026-04-08-faq-event-mode.md`) в коде не читает никто | удалить оба и строку `.gitignore`. **Исполнено:** #6556 | Зуб, Баюн |
| `docker/sound/config/voice_assistant/secrets.yaml.example` (с 12.10.2025, перенесён в #3654) и `src/rob_box_voice/config/secrets.yaml.example` | **срез 3, измерено:** файл `secrets.yaml` не читает ни один код — `git grep secrets.yaml` по `src`, `docker`, `scripts`, `tests`, `.github` находит только документы и `.gitignore`. Ключи узлы берут из окружения (`os.getenv("MINIMAX_API_KEY")` и т. п.), compose кладёт их из `docker/sound/.env.secrets` (`env_file`, шаблон `docker/sound/.env.secrets.template`, проверка — шаг «[Sound Pi] Check .env.secrets» в `L-Deploy and Verify.yml`). На Sound Pi 20.12 `secrets.yaml` нет, `.env.secrets` есть (`ls`, только имена). Две копии образца ещё и в разных форматах: у робота — имена переменных окружения, в пакете — свои ключи и `ollama_url` | удалить оба образца и поправить инструкции: `docker/sound/README.md:64`, `src/rob_box_voice/README.md:202-209`. **Исполнено (Sound):** образец робота и README Sound — #6639; `.gitignore` каталога оставлен как защита | Зуб; копия пакета и его README — Баюн |
| `cyclonedds.xml` ×2, `oakd_apriltag_only.launch.py` | §3.2 | — | — |

Попутно: `scripts/lint/seam_allowlist.json:44` называет путь `docker/vision/config/telegram_bot/telegram_bot.yaml` — файла там нет с переезда голоса на Sound Pi (ADR-0159), он в `docker/sound/config/telegram_bot/`. **Исполнено:** #6556.

---

## 15. Конфиги и файлы запуска в двух копиях

Сравнение разобранного YAML (ключи и значения, комментарии в счёт не идут): конфиг из `docker/*/config/**` против одноимённого файла пакета в `src/`. 11 пар.

| Пара | Что расходится | Что это значит |
|---|---|---|
| `voice_assistant/mcp_server.yaml`, `command_node.yaml`, `led_node.yaml` | ничего (первая — байт в байт) | — |
| `audio_node.yaml`, `tts_node.yaml` | в копии пакета есть `metrics_port` (9113, 9110), в копии робота ключа нет | умолчание в коде узла то же (`declare_parameter('metrics_port', 9113)` и `9110`) — на роботе работает так же |
| `speaker_id_node.yaml` | только в пакете: `metrics_port: 9112`, `resemblyzer_warmup_on_start: true` | умолчания в коде те же. Но `test_issue_2609_torch_lazy_and_cpu_only.py` требует, чтобы YAML задавал `resemblyzer_warmup_on_start` явно, и читает копию пакета — у робота ключа нет, тест этого не видит |
| `stt_node.yaml` | только у робота: `aec_mode: hardware`; только в пакете: `metrics_port`, `minimax_stt_api_key`, `stt_phrase_budget_s`; `provider_state_file` — у робота путь, в пакете пусто | четыре ключа «только в одной копии» равны умолчаниям кода (`hardware`, 9111, пусто, 20,0); путь состояния у робота тоже равен умолчанию, пустое значение пакета отключает запись — разница намеренная |
| `dialog_node.yaml`, `sound_node.yaml` | `sound_answer_clip_dir`: у робота `/ws/sound_pack/sound_answer`, в пакете пусто | намеренная разница (каталог есть только в образе) |
| `docker/sound/config/telegram_bot/telegram_bot.yaml` и `src/rob_box_telegram/config/telegram_bot.yaml` | **копия пакета не действует вовсе:** её секция — `telegram_bot:`, а узел зовётся `telegram_node` (`telegram_node.py:232`); темы камер в ней старые (`/camera/rgb/…`, `/camera_up/…`) | файл ставится в `share/rob_box_telegram/config` (`setup.py:14`), но его никто не читает: файла запуска в пакете нет, робот передаёт `/config/telegram_bot/telegram_bot.yaml` (`start_telegram_bot.sh:51`). Удалить копию пакета — Зуб. **Исполнено:** #6556 |
| `docker/main/config/teleop/joystick_params.yaml` и `src/rob_box_teleop/config/joystick_params.yaml` | копия пакета отстала: `max_angular_speed` 15,0 против 1,0 у робота, `device_name` другой, восьми ключей SBUS нет, один ключ свой (`check_interval`) | копия ставится в `share/rob_box_teleop/config` (`setup.py:15`) и никем не читается: робот берёт `/config/teleop/joystick_params.yaml` (`start_teleop.sh:11`). Удалить копию пакета или сделать её единственной — Мотор. **Исполнено:** #6559 (копия пакета и строка `data_files` удалены) |

Итог по конфигам голоса: девять пар расходятся текстом (§3.3), но по смыслу — семью ключами, которые есть лишь в одной копии и совпадают с умолчаниями кода, и двумя намеренными путями. На поведение робота расхождение не влияет (по коду; запуском не проверял). Обе копии читают `src/rob_box_voice/test/test_yaml_param_consistency.py`, `test/unit/core/test_dialogue_state_paths.py`, три теста `tests/unit/dialog/test_robot_*_0167.py`; только копию пакета — `test_issue_2609_…`, `test_issue_3993_band_high_live_case.py`.

**Файл запуска голоса тоже в двух копиях.** Робот запускает `/config/voice_assistant/voice_assistant_headless.launch.py` (`start_voice_assistant.sh:177,181`; его же проверяет сборка образа — `docker/sound/voice_assistant/Dockerfile:347`). `src/rob_box_voice/launch/voice_assistant.launch.py` (233 строки против 198) читают только два теста, которые держат копии согласованными (`src/rob_box_core/test/test_dialog_engine.py`, `src/rob_box_mcp_tools/test/test_player_owner_wiring.py`), и документы; `src/rob_box_voice/launch/basic_test.launch.py` — только `INSTALL.md`. Вопрос Баюну тот же, что про YAML: одна правда — файл запуска рядом с конфигами робота или в пакете. **Исполнено:** #6650 — оба файла остаются; у пакетного `config_dir` обязателен, у файла робота умолчание — `/config/voice_assistant`, а не каталог пакета; `start_voice_assistant.sh` без конфигов робота падает явно, а не уходит на YAML образа.

---

## 16. Живые документы: команды со следами Humble

Живыми считал `docs/{runbooks,guides,development,architecture,deployment,e2e,process,packages}`, `docs/README.md`, корневые `README.md` и `CONTEXT.md`, а также `*.md` в `docker/`, `src/`, `scripts/`, `tools/`, `host/`, `.agents/`; без каталогов `archive/` и без датированных записей (имя файла начинается с даты). Измерено: следы есть в 60 документах, 182 строки — 62 внутри блоков кода, 77 в коде внутри строки, 43 в рассказе. Командой считаю первые два вида: **139 строк в 43 документах**.

| Что названо | Строк | Что делать |
|---|---|---|
| тег образа с дистрибутивом (`voice-assistant-humble-latest`, `nav2-humble-dev-…`) | 82 | часть — правила именования и примеры команд (править на `<дистрибутив>`), часть — записи замеров с именем образа (не править). Различить может только хозяин документа |
| окружение и пакеты ROS (`source /opt/ros/humble/setup.bash`, `ros-humble-…`, `/opt/ros/humble/lib/…`) | 41 | править: `source /opt/ros/$ROS_DISTRO/setup.bash` внутри контейнера или вызов через `docker/common/scripts/ros_tool.sh`; имена пакетов — `ros-lyrical-…` |
| Ubuntu 22.04 / `jammy` | 5 | сборочная машина и кеш apt: сверить при переключении |
| Python 3.10 | 4 | `docs/deployment/hailo-vendor-artifacts.md` — колесо Hailo, см. §2 |
| прочее | 7 | по месту |

По каталогам (документов / строк): `docs/development` 6 / 36, `docs/guides` 8 / 19, `docker` 6 / 17, `docs/architecture` 5 / 15, `src` 6 / 15, `docs/deployment` 2 / 13, `docs/runbooks` 4 / 9, `docs/e2e` 2 / 5, `docs/process` 1 / 5, `docs/packages` 1 / 3, `.agents` 1 / 1, `scripts` 1 / 1.

**Исполнено:** #6823 — 26 документов: `README.md`, `docs/architecture/{README,SOFTWARE,SYSTEM_OVERVIEW}.md`, `docs/deployment/DEPLOYMENT_WORKFLOW.md`, `docs/development/{AGENT_GUIDE,DOCKER_STANDARDS,DOCKER_TAG_MANAGEMENT,DOCKER_SUBMODULE_CACHE,TEST_COVERAGE_STRATEGY}.md`, `docs/development/agents/structure-agent.md`, `docs/guides/{NAV2_SETUP,QUICK_START,TROUBLESHOOTING,BASH_ALIASES,SINGLE_SERVICE_BUILD,harness-quickstart}.md`, `docs/runbooks/{hil-turns,hil-video}.md`, `docs/e2e/turn_occasion_scenario.md`, `docs/packages/MAPPING_COMMANDS_TESTING.md`, `scripts/dialogue/README.md`, `src/rob_box_mcp_tools/test/README.md`, `src/rob_box_teleop/{README,QUICKSTART}.md`, `tools/diagnostics/README.md` (`tools/gui/` удалён в #6815). Не тронуто намеренно: записи замеров и разборов с именами образов, датированные документы, история релизов (`docs/process/HOTFIX.md`), объяснения поведения Humble (CONTEXT.md, meta-quest-api.md, §13 — Кузнец), документы хозяев разделов `docker/build/*`, `quest-site-probe.md` (Шкипер, там Humble — откат), `hailo-vendor-artifacts.md` (колесо Hailo, Сокол) (Штурман).

Полный список; номера строк — на `94296ef41`:

| Документ | Строк | Что названо | Номера строк |
|---|---|---|---|
| `docs/runbooks/hil-turns.md` | 2 | окружение ROS 2 | 337, 341 |
| `docs/runbooks/hil-video.md` | 4 | окружение ROS 3, прочее 1 | 251, 254, 500, 599 |
| `docs/runbooks/hil-vision.md` | 1 | теги 1 | 82 |
| `docs/runbooks/quest-site-probe.md` | 2 | теги 2 | 13, 800 |
| `docs/guides/APRILTAG_INTEGRATION_QUICKREF.md` | 2 | окружение ROS 1, теги 1 | 24, 94 |
| `docs/guides/BASH_ALIASES.md` | 1 | теги 1 | 95 |
| `docs/guides/MIGRATION_APRILTAG_INTEGRATION.md` | 3 | теги 3 | 74, 75, 76 |
| `docs/guides/MINIMAX_TTS_GETTING_STARTED.md` | 3 | окружение ROS 3 | 31, 188, 226 |
| `docs/guides/NAV2_SETUP.md` | 2 | теги 2 | 186, 309 |
| `docs/guides/SINGLE_SERVICE_BUILD.md` | 5 | теги 5 | 243, 244, 245, 321, 337 **Исполнено (Юнга, 22.12):** удалён, живое — в `docs/CI_CD_PIPELINE.md` |
| `docs/guides/TROUBLESHOOTING.md` | 1 | окружение ROS 1 | 268 |
| `docs/guides/ceiling-camera-calibration.md` | 2 | окружение ROS 2 | 108, 149 |
| `docs/architecture/SOFTWARE.md` | 8 | теги 7, окружение ROS 1 | 562, 568, 575, 581, 587, 603, 610, 690. **Исполнено (Юнга, 22.12):** удалён, состояние октября 2025; живое — в `SYSTEM_OVERVIEW.md` |
| `docs/architecture/SYSTEM_OVERVIEW.md` | 1 | теги 1 | 507. **Исполнено (Юнга, 22.12):** переписан |
| `docs/architecture/nav2-sigill-static-analysis.md` | 4 | окружение ROS 3, теги 1 | 15, 23, 24, 30 |
| `docs/architecture/ros2-audio-contract-spec.md` | 1 | окружение ROS 1 | 386 |
| `docs/architecture/tts-picker-ros-path.md` | 1 | прочее 1 | 272 |
| `docs/deployment/DEPLOYMENT_WORKFLOW.md` | 9 | теги 8, окружение ROS 1 | 155, 164, 175, 176, 177, 562, 629, 630, 1058. **Исполнено (Юнга, 23.12):** переписан |
| `docs/deployment/hailo-vendor-artifacts.md` | 4 | Python 3.10 4 | 29, 84, 114, 135 |
| `docs/development/AGENT_GUIDE.md` | 11 | теги 9, окружение ROS 2 | 38, 336, 351, 352, 353, 356, 357, 358, 378, 410, 980. **Исполнено (Юнга, 22.12):** удалён, точка входа — `AGENTS.md` |
| `docs/development/DOCKER_STANDARDS.md` | 12 | окружение ROS 5, теги 4, прочее 3 | 145, 146, 150, 164, 330, 343, 386, 511, 512, 517, 558, 561 |
| `docs/development/DOCKER_SUBMODULE_CACHE.md` | 1 | окружение ROS 1 | 22 |
| `docs/development/DOCKER_TAG_MANAGEMENT.md` | 10 | теги 10 | 11, 12, 13, 58, 59, 60, 182, 255, 256, 257. **Исполнено (Юнга, 23.12):** удалён вместе со скриптами, которые описывал |
| `docs/development/STAGE_1_TESTING_GUIDE.md` | 1 | прочее 1 | 365. **Исполнено (Юнга, 22.12):** удалён |
| `docs/development/agents/structure-agent.md` | 1 | окружение ROS 1 | 191. **Исполнено (Юнга, 22.12):** удалён |
| `docs/e2e/night-voice-marathon.md` | 1 | окружение ROS 1 | 524 |
| `docs/e2e/turn_occasion_scenario.md` | 4 | окружение ROS 4 | 527, 529, 538, 578 |
| `docs/packages/MAPPING_COMMANDS_TESTING.md` | 3 | окружение ROS 2, теги 1 | 112, 129, 147 |
| `docs/process/HOTFIX.md` | 5 | теги 5 | 48, 56, 62, 77, 83 |
| `.agents/issues/phase-1.6-caddy-docker-cert.md` | 1 | теги 1 | 151 |
| `docker/base/vendor/README.md` | 5 | окружение ROS 4, Ubuntu 22.04 1 | 5, 8, 9, 10, 11 |
| `docker/build/APT_CACHER_NG_GUIDE.md` | 3 | Ubuntu 22.04 2, прочее 1 | 120, 123, 380 **Исполнено:** переписан, #6833 |
| `docker/build/QUICKSTART.md` | 1 | Ubuntu 22.04 1 | 326 **Исполнено:** #6833 (и адрес сборочной машины 10.1.1.5 → 192.168.2.122 там и в `README.md`) |
| `docker/build/docs/REGISTRY_CLEANUP.md` | 4 | теги 4 | 16, 17, 21, 58 **Исполнено:** #6833 (`humble-final` — имя канала, оставлено) |
| `docker/monitoring/README.md` | 1 | Ubuntu 22.04 1 | 75 |
| `docker/sound/README.md` | 3 | теги 3 | 114, 119, 133 |
| `scripts/nav2/controller_image_check/README.md` | 1 | теги 1 | 53 |
| `src/rob_box_mcp_tools/test/README.md` | 1 | окружение ROS 1 | 342 |
| `src/rob_box_teleop/QUICKSTART.md` | 1 | теги 1 | 69 |
| `src/rob_box_voice/README.md` | 1 | окружение ROS 1 | 75 |
| `src/rob_box_voice/docs/STT_TTS_RESEARCH.md` | 1 | окружение ROS 1 | 511 |
| `src/rob_box_voice/docs/VOICE_ASSISTANT_AUDIT.md` | 10 | теги 10 | 147, 179, 180, 220, 221, 237, 238, 239, 379, 514 |
| `src/rob_box_voice/docs/VOICE_OPTIMIZATION.md` | 1 | теги 1 | 164 |

Сырьё с текстом каждой строки — у меня в `pass7_docs.json` (в репозиторий не кладу). Своё — `docker/sound/README.md`, `src/rob_box_voice/README.md`, `docs/e2e/night-voice-marathon.md`, `docs/guides/MINIMAX_TTS_GETTING_STARTED.md` — поправлю отдельным PR до переключения. **Исполнено:** #6528 (влит 20.12).

---

## 17. План ADR-0166: что исполнено

Решение владельца `d-20261105-repo-structure` утвердило план из десяти шагов. Измерено по дереву ветки:

| Шаг | Что | Состояние |
|---|---|---|
| 2 | корневой мусор (`clog`, `coverage.json`, `.actrc`, `.devcontainer/` …) | исполнен: путей нет |
| 3 | мёртвые тесты и скрипты (`tests/integration/`, `docker/scripts/start_*.sh`, `build-all-local.yml` …) | исполнен |
| 5 | `src/rob_box_description/URDF_EXPORT/` | исполнен |
| 6 | мелкие переносы | **исполняется по пунктам:** `examples/tts_minimax_example.py` лежит в корне (цель — `src/rob_box_llm/examples/`; **цель снята** — `src/rob_box_llm` в монорепо нет с #6858, пример — потребитель API ядра, его зовут гайды MiniMax TTS, остаётся в `examples/`); `tools/diagnostics/` — **исполнено:** #6942 (`vesc_can_plot.py` — в `scripts/diagnostics/`; четыре скрипта одометрии и README удалены); `docker/scripts/` — **исполнено:** #6559 (`scripts/diagnostics/power/`); `scripts/tests/` — **исполнено:** #6943 (`tests/vision/cold_start/fixtures/`); в корне `scripts/` — **исполнено (Юнга, 22.12):** `av27_voice_picker_smoke.py` и `md_to_pdf.py` удалены (`vision_pi_healthcheck.sh` удалён раньше: его заменил `scripts/monitoring/board_snapshot.sh` для любой из трёх плат); `vision-cold-start-test.yml` — **исполнено:** #6943 (`G-Vision-Cold-Start-Tests.yml`) |
| 7 | `scripts/dialogue/` → `scripts/dialog/console/` | **не исполнен:** 5 файлов на месте. Правки `G-Dialog-Core-Package.yml` и `packaging/` больше не нужны (оба удалены, #6853); держит путь колонки — `docs/runbooks/station-igor-install.md` (`/data/opt/rbx/core/scripts/dialogue/.env` на устройстве): переносить вместе с установщиком колонки (Баюн, 22.12) |
| 8 | `local_test/` → `tools/dev/`, `RENARDO_REFERENCE.md` → `docker/sound/config/` | исполнен |
| 9 | стенд звука TTS (`tts_audio_bench/`, четыре инструмента в `tools/`) | исполнен: удалён |
| 10 | по ответам владельца | `rob_box_bringup`, `robot_sensor_hub_msg`, `.vscode/` оставлены; `.pre-commit-config.yaml` и `tests/e2e/live/` в дереве нет; в `evidence/` от материалов до 01.10.2026 осталось 10 файлов в двух каталогах — оба читает код (`speaker_embeddings.py`, `e2e_voice_lib.sh`) |

Шаги 6 и 7 с Lyrical не связаны, но это уже принятое решение: при уборке их проще исполнить теми же PR, что и перенос консоли (§19).

---

## 18. `tools/`, `host/`, `sound_pack/`, тесты вне `tests/unit`

Тем же правилом «кто читает», что в §1.

| Раздел | Файлов | Что нашёл |
|---|---|---|
| `tools/` | 58 | 8 файлов не называет никто, 24 — только документы: `tools/animation_editor/` (15 файлов, октябрь 2025; линтер и dependabot его знают, запуска нет), `tools/dev/` (18 файлов — бывший `local_test/`), `tools/gui/`, `tools/led_face_lab/`, `tools/diagnostics/`. Это инструменты, которые зовут руками: по ссылкам живое от мёртвого не отличить. Судьбу `tools/dev/` решал владелец 05.11.2026 — оставить; остальное не спрашивали **Исполнено (Зуб, 21.12):** #6815 — удалены `tools/animation_editor/` (15 файлов: правил PNG-кадры `src/rob_box_animations/animations/manifests`, а их и PNG-плеер убрал #3732 21.10.2026 — лицо процедурное; плюс записи в `dependabot.yml`, `G-Lint Code.yml`, `LINTING_GUIDE.md`) и `tools/gui/` (пульт tkinter: темы `/voice/tts/request`, `/voice/animation/request`, `/voice/dialogue/response` в коде робота не слушает никто — только тесты; с ПК не запускается с #5411, обёртку запуска убрал владелец 15.12). `tools/diagnostics/` и `tools/led_face_lab/` — живые (читатели: `tests/unit/scripts/test_vesc_can_plot.py`, `docker/vision/config/led_matrix/face_node.yaml`, тесты голоса). **Исполнено (Юнга, 22.12):** #6942 — в `tools/diagnostics/` живым был один `vesc_can_plot.py`, он в `scripts/diagnostics/`; остальное удалено (Мотор) |
| `host/` | 65 | живой раздел: `host/chuangong/` — агент доставки, его тесты CI гоняет каталогом (`G-Lint Code.yml:317`), ставит `scripts/setup/setup_node.sh`. Замечание из §8 про `stage.py:109,363` остаётся |
| `sound_pack/` | 75 | все звуки названы в `sound_catalog.json` или в коде. Без читателя: `download_sounds.ps1` и `measure_durations.py` (19.02.2026) — разовые инструменты подготовки пака. **Исполнено:** #6813 — оба удалены (первый ничего не качал, второй писал `durations.json`, который не читает никто); README пака — 54 MP3 |
| `tests/vision/cold_start/` | 4 | гоняет `G-Vision-Cold-Start-Tests.yml` каталогом |
| `tests/ci/dialog_core_pin/` | 6 | гоняет `G-Dialog-Core-Pin-Guard.yml` |
| `tests/dialog_adapters/` | 2 | гоняет `G-Lint Code.yml:215-216` |

`tests/unit/**` (397 файлов) CI гоняет целиком в четырёх частях; полноту сверяет `tests/unit/test_ci_covers_unit_dirs.py`.

---

## 19. Консоль площадки

Раздел прошёл сам хозяин — Шкипер (доска KEK, 20.12.2026 00:24Z); мёртвого кода не нашёл. Удаления и переносы — после переключения.

| Что | Чем доказано (Шкипер) | Что сделать |
|---|---|---|
| `docker/sound/quest/` (Dockerfile, Caddyfile) и `docker/sound/scripts/quest/start_quest.sh` лежат в каталоге Sound Pi | образ `site_only` (`docker/build-manifest.yaml`), запускает его только `docker/site/compose*.yaml`; на роботе консоли нет с 15.12.2026 | **Исполнено: #6800** — всё в `docker/site/quest/` (Dockerfile, Caddyfile, `scripts/start_quest.sh` — не в `docker/site/scripts/`: тот каталог томом берут ворота, и шаг выкатки просил бы перезапустить их из-за скрипта консоли) — с манифестом, томами трёх compose, фильтрами workflow и стражами |
| 8 строк комментариев про `ros:humble-ros-base` и `voice-assistant-humble` в `docker/sound/quest/Dockerfile` | `git grep -n humble` | **Исполнено: #6800** |
| `scripts/quest/probe_record.sh:48` — умолчание `${ROS_DISTRO:-humble}` | в контейнере `nav2` переменная задана, работает и на Lyrical | **Исполнено: #6800** — без `ROS_DISTRO` понятная ошибка |
| `src/rob_box_quest/rob_box_quest/streams/camera.py:9` — «без `cv_bridge`: собран под numpy 1.x» | пояснение обхода | **Исполнено: #6800** — проверено 21.12.2026 на `quest-lyrical-dev-162145b-amd64`: numpy 2.3.5, пакета `cv_bridge` в образе нет — кадр по-прежнему numpy + `cv2.imencode`; пояснение переписано |
| `docs/runbooks/quest-site-probe.md` — регламент вперемешку с дневником пробы Э1 | 780 строк, регламент — разделы 3, 5, 6, 8 | **Исполнено: #6827** — «Состояние» регламента на 21.12, история пробы Э1 → `docs/research/2026-12-12-quest-site-probe-e1.md`. Раздел 4 (замеры со шлемом) остаётся в регламенте: он не исполнялся и нужен владельцу |
| образы `quest-humble-dev-*-amd64` и база `ros2-zenoh-humble-amd64` в реестре katana | список тегов реестра | демон katana — **исполнено 21.12.2026** (Шкипер: удержаны `quest-humble-dev-7ebdae9-amd64` и образы наборов №3–№6); реестр — чистка Боцмана (`cleanup_registry.sh`) |
| каталог `~/rob_box_site_lyr_trial/` на katana | пробы до переноса в репозиторий | удалит после переключения |

---

## 20. `docker/common`: конфиги zenoh

**Срез 3, 20.12.2026 вечер** — по карточке #6441 и замеру Шкипера (доска KEK, 19.12.2026 23:48Z, задача A, строки 4 и 5 таблицы). В первые два среза раздел не попал: `docker/common` я мерил только поиском Humble. Хозяин `docker/common` — Боцман. Пометки Шкипера: **[З]** — замерено (образы `quest-lyrical-dev-008017a-amd64` и `quest-humble-dev-01b4065-amd64`, боевой роутер площадки, проба линка), **[Ч]** — прочитано (README, `docs/design.md` и CHANGELOG ветки `lyrical` репозитория `ros2/rmw_zenoh`).

| Что | Чем доказано | Что сделать | Хозяин |
|---|---|---|---|
| Блок `qos.publication` в `docker/common/config/zenoh_session_config.json5:811-862`: `congestion_control: "drop"` по ключам `rt/rtabmap/**`, `rt/local_costmap/**`, `rt/global_costmap/**`, `rt/camera/**`, `rt/ceiling_camera/**` (с #3652, 19.10.2026) | [З] ни одно правило не совпадает ни с одним ключом ни на Humble (`rmw_zenoh` 0.1.11), ни на Lyrical (0.10.9): у узла ключ `<домен>/<тема>/<тип>/<хеш>`, на роутере ещё приставка `robots/<ROBOT_ID>/`. `rt/` — приставка имён тем ROS 2 в DDS, у `rmw_zenoh` её нет. [Ч] `rmw_zenoh` сам ставит DROP всем издателям, кроме RELIABLE + KEEP_ALL (тем — BLOCK), — для большинства тем блок ещё и лишний | **Исполнено: #6668** (блок убран, в конфиге — пояснение, как писать своё правило). Было: #6441 — убрать блок или переписать по настоящим ключам (`*/rtabmap/**` и т. п., без приставки `robots/…` — её добавляет сессия). На Lyrical у тем с `uint8[]` (кадры, звук, облака) второй ключ `…/_buf_cpu`, поэтому правило должно кончаться на `/**` | Боцман |
| Сторож мёртвого правила: `tests/unit/docker/test_ceiling_camera_apriltag.py:234-239`, `test_new_topics_fall_under_droppable_zenoh_qos` (#4364) | по коду: проверяет только, что строка `"rt/ceiling_camera/**"` есть в конфиге. Тест зелёный, а правило не действует; в докстринге обещано «картинка 5 Гц не душит транспорт» | **Исполнено: #6668** — сторож убран вместе с правилом, вместо него `tests/unit/docker/test_common_zenoh_config.py` (#6441: правил `rt/…` нет) | Сокол, Боцман |
| `docker/common/config/zenoh_session_config.json5` (863 строки) и `docker/common/config/zenoh_router_config.json5` (814 строк) — полные копии штатных конфигов со своими правками | [З] штатные файлы пакетов Humble и Lyrical совпадают байт в байт — от смены дистрибутива копии не устарели. Наши отличия намеренные (адреса, очереди 2 → 4/16, `wait_before_close`, размеры пакета и буфера из переменных, REST, `namespace`), но форма отстала: нет ключей `region_name`, `gateway.south`, `transport_optimization.messages`, `listen: true` и `autoconnect` — в старой записи. zenoh 1.10 старую запись читает [З] | сейчас ничего. При уборке — штатный файл пакета и около десятка своих значений через `ZENOH_CONFIG_OVERRIDE` (переопределения ложатся поверх конфига [Ч]; так уже делает `docker/common/scripts/ros_tool.sh:148`) — дрейфа копии не станет | Боцман |
