# Опись к уборке ветки `feature/lyrical`: что мертво на Lyrical, что дублируется, что держится ради Humble

| Поле | Значение |
|---|---|
| Статус | Опись. **Ничего не удалено и не перенесено.** Удаления — отдельными PR после первого запуска робота на Lyrical, каждый хозяин — своё |
| Дата | 2026-12-20 |
| Автор | Зуб (`zub`) по задаче Штурмана (доска KEK, 19.12.2026 23:27Z, задача B); слово владельца — ТГ 19.12.2026 21:32Z: после запуска на Lyrical убрать лишний и старый код, документацию, docker-папки, workflow |
| Эпик | #6302 |
| База | `feature/lyrical` @ `60c3d546a` (19.12.2026 23:35Z); develop @ `cd34ce9e2` — точка последнего слияния (#6429) |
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
| `.planning/phases/05-lyrical-migration/` (`05-01-PLAN.md`, `05-01-SUMMARY.md`, `05-02-PLAN.md`, `05-ACCEPTANCE.md`, `05-CONTEXT.md`, `05-RESEARCH.md`) | 6 | каталог фазы называют три документа, код — нет; в develop каталога `.planning/` нет, а `docs/README.md:58` прямо говорит: «`.planning/` (GSD, 15.05–28.07.2026) удалены, история — в git… Эти каталоги не заводить заново» | **удалить**: ветка вернула каталог из прошлой попытки перехода (27.07.2026); 244 строки про Humble — **Штурман** |
| `docs/plans/lyrical-migration-plan.md` (27.07.2026) | 1 | три документа | план прошлой попытки («Python 3.14 — предположительно»); пометить историческим или заменить итогом #6302 — **Штурман** |
| `docs/reports/ZENOH_LYRICAL_REVIEW_2026-08-21.md` | 1 | никто (0 ссылок) | сверить с записью Шкипера по задаче A (Zenoh в Lyrical); устаревшее — в архив — **Шкипер** |

Удалён один файл: `docker/main/nav2/bond_heartbeat_period.patch`.

---

## 3. `docker/**`

347 файлов. Хозяева: базы и Main — Мотор; Nav2 и сим — Штурман, Кузнец; Vision — Сокол; Sound — Зуб; консоль и площадка — Шкипер; сборка — Боцман.

### 3.1. Держится ради Humble

| Что | Чем доказано | Когда убирать | Хозяин |
|---|---|---|---|
| `docker/base/vendor/*.deb` — 4 файла, **22,2 МБ** (`ros-humble-rmw-zenoh-cpp` и `zenoh-cpp-vendor` 0.1.11 для arm64 и amd64), `docker/base/scripts/download_rmw_debs.sh`, `docker/base/vendor/README.md` | измерено: Dockerfile баз ветки каталог не читают; `README.md` — «нужны только для Humble»; сторож `tests/unit/docker/test_zenoh_vendored_apt.py::test_vendored_debs_stay_humble_only` | после переключения робота; вместе с ними — две строки про `RMW_ZENOH_VENDOR` в `.github/workflows/L-Build Base Images.yml:28-29` и сам сторож | Мотор |
| Патчи Nav2 под 1.1.x: `behavior_costmap_freshness`, `controller_goal_tf_epoch`, `controller_goal_tf_fail`, `controller_progress_abort`, `controller_stuck_against`, `costmap_publish_on_clear`, `navfn_gradient_origin`, `navfn_refuse_unknown_tail` (`docker/main/nav2/*.patch`, 8 файлов) | измерено: в `docker/main/nav2/Dockerfile` ветки слова `.patch` нет (в develop — 36 упоминаний). 11 тестов ждут патчи и краснеют на ветке (10 в `G: Lint Code`, 1 в `G: Run Tests`; прогон 50554479880) | по одному: перенести на Nav2 1.5 или снять вместе с тестом. `controller_goal_tf_epoch.patch` в ветке не читает никто, даже тесты (в develop его применяет Dockerfile) | Штурман, Кузнец |
| `docker/sim/fortress_gpu_lidar_clamp.patch` | измерено: 0 читателей в ветке (в develop его применяет `docker/sim/Dockerfile`); по коду: `docker/sim/Dockerfile:116` ветки — «Патч Ogre2 для Fortress #5003 не применяется к Jetty. Проверить края сканов» | после проверки краёв сканов на Jetty — удалить | Штурман |
| Слова про Humble в рабочих конфигах: `docker/main/config/nav2/behavior_trees/follow_person.xml:7`, `navigate_to_pose_w_replanning.xml:13,38`, `docker/main/scripts/rtabmap/patch_rtabmap_launch.py:19`, `docker/vision/scripts/ceiling-camera/ceiling_tag_feed.py:6` | по коду: комментарии ссылаются на поведение пакетов Humble (`RecoveryNode`, `CoreWrapper` 0.23.13, `cv_bridge` 3.2.1) | при проверке каждого обхода на Lyrical (см. §6.2) | хозяин файла |
| `.env.example:41-44`, `docker/vision/.env.example:63-66` — «Production на Humble (по умолчанию)» | по коду | при переключении | Боцман |

### 3.2. Мёртвое (не связано с Lyrical)

| Что | Чем доказано | Вердикт | Хозяин |
|---|---|---|---|
| `docker/main/config/cyclonedds.xml`, `docker/vision/config/cyclonedds.xml` (08.10.2025) | измерено: читателей нет; слово `cyclonedds` — только в комментариях пяти Dockerfile («общие конфиги: zenoh, cyclonedds»). RMW во всех образах — `rmw_zenoh_cpp` | удалить оба и поправить пять комментариев | Мотор, Сокол |
| `docker/scripts/` — `check_power_status.sh`, `check_usb_devices.sh`, `monitor_power_live.sh`, `power_help.sh` (10.10.2025), `setup_can0.sh` (24.07.2026) | измерено: читатель один — `power_help.sh` называет соседей; workflow, compose и тесты каталог не знают | ADR-0166 уже решила: перенести в `scripts/diagnostics/power/` и поправить пути в `power_help.sh` — **не сделано** | Мотор |
| `docker/vision/apriltag/Dockerfile` | измерено: читатель один — `.github/workflows/L-Build Single Service.yml`; службы `apriltag` в `docker/vision/docker-compose.yaml` нет, детектор меток живёт в `ceiling-camera` и `oak-d` | удалить Dockerfile и ветку в workflow, если отдельный образ не нужен | Сокол |
| `docker/build/APT_CACHER_NG_IMPLEMENTATION.md`, `DEPLOYMENT_SUMMARY.md`, `docker/build/scripts/check_base_images_status.sh`, `setup_buildx_with_apt_cache.sh` (октябрь 2025) | измерено: 0 читателей | в архив документации или удалить | Боцман |
| `docker/build/test/Dockerfile` (28.10.2025) | измерено: читают `docker/build/scripts/test_apt_cache_simple.sh` и сторож `test_ros_single_sync.py` | оставить, если проба кеша apt ещё нужна; иначе убрать вместе с пробой | Боцман |
| `docker/main/scripts/nav2/start_nav2.sh` | измерено: в коде не упоминается, только в четырёх документах; compose запускает `start_nav2_direct.sh` (33 читателя) | удалить | Штурман |
| `docker/vision/scripts/build_voice_assistant.sh`, `setup_lidar.sh`, `build_base_images.sh`; `docker/main/scripts/build_base_images.sh` | измерено: по одному упоминанию в документах; голос с ADR-0159 живёт на Sound Pi, лидар — на Main Pi | удалить | Сокол, Мотор |
| `docker/vision/config/oak-d/launch/oakd_apriltag_only.launch.py` | измерено: одно упоминание в документе | проверить, запускает ли его кто-то руками | Сокол |

### 3.3. Дубли

| Что | Чем доказано | Вердикт |
|---|---|---|
| `docker/main/scripts/switch_version.sh` = `docker/vision/scripts/switch_version.sh` | один blob | один общий в `docker/common/scripts/` или удалить оба (читают только документы) |
| **Конфиги узлов голоса в двух копиях:** `docker/sound/config/voice_assistant/<узел>.yaml` и `src/rob_box_voice/config/<узел>.yaml` — 10 пар (`audio_node`, `command_node`, `dialog_node`, `led_node`, `mcp_server`, `sound_node`, `speaker_id_node`, `stt_node`, `tts_node`, `secrets.yaml.example`) | измерено: одинакова одна пара (`mcp_server.yaml`, один blob), девять расходятся — `stt_node` на 96 строк, `audio_node` на 81, `tts_node` на 73, `speaker_id_node` на 46, `led_node` на 37. По коду: робот читает копию compose (`config_dir:=/config/voice_assistant` в `start_voice_assistant.sh`), копия пакета ставится в образ как умолчание файла запуска; в самих файлах написано «две копии» | одна правда: либо пакет без своих YAML, либо compose без своих. Пока копий две, тест на копии пакета не говорит ничего о роботе — Зуб, Баюн |
| `docker/sound/config/persona.txt`, `operator_persona.txt` = `src/rob_box_dialog/test/fixtures/robot_profile/*` | один blob | образец теста — копия боевого профиля; оставить, если сверку держит тест |

Всего дублей по blob от 200 байт — 31 группа, 89 КБ лишнего. Девятнадцать из них — `.msg` (см. §6.1).

---

## 4. `scripts/**`

589 файлов. Хозяева: стенд и навигация — Штурман; сборка, выкатка, CI — Боцман; голос и музыка — Зуб, Баюн; зрение — Сокол.

### 4.1. Зашитый Humble в рабочих строках

Измерено: 61 строка в 49 файлах (из них часть — пояснения в докстрингах). Раскладка по судьбе:

| Группа | Строк | Состояние |
|---|---|---|
| Голос и музыка: `scripts/music/**`, `scripts/robot_dev/{inject,hotpatch}.sh`, `scripts/maintenance/{speaker_db_admin,measure_doa}.py`, `scripts/ci/e2e/e2e_voice_{lib,test}.sh`, `scripts/research/minimax_model_compat_probe.py` (13 файлов) | 21 | PR #6437 (к вливанию) |
| Лица, сцены, потолочная камера | — | #6423 влит |
| Стенд и навигация: `scripts/hil/**` (10 файлов), `scripts/nav2/controller_image_check/inside.sh` | 24 | в работе у Штурмана |
| Пояснения в `scripts/build/build.py`, `scripts/ci/build_site_image.py`, `scripts/ci/gen_build_matrix.py`, `scripts/deploy/plan_recreate.py`, `scripts/quest/render_site_gateway.py` | 7 | текст про кеш и теги Humble; поправить при переключении — Боцман, Шкипер |
| `scripts/ci/e2e/restart_runners.sh:12` — образ `voice-assistant-humble-test` | 1 | ничей; при переключении — Боцман |
| `scripts/quest/probe_record.sh:48`, `scripts/diagnostics/nav2_sigill_capture.sh:37`, `scripts/build/buildx_build.sh:174` — умолчание `humble` в `${ROS_DISTRO:-humble}` и ветке `case` | 3 | при переключении умолчание сменить на `lyrical` — хозяева файлов |
| Пояснения про поведение Humble в докстрингах (`scripts/hil/turns/planwatch.py`, `scripts/hil/video/route.py`, `scripts/nav2/scan_drop_lag.py`, `scripts/hil/repeat/m1_topics.py`) | 5 | перепроверить вместе с обходами из §6.2 |

Замер к этой группе (образ голоса Lyrical, 19.12.2026): форма `source /opt/ros/humble/setup.bash; source /ws/install/setup.bash; …` работает — подложку подключает рабочее пространство; ломаются формы с `&&`, без рабочего пространства и зашитые пути. Подробно — PR #6437.

### 4.2. Скрипты, которые читают только документы или никто

Измерено: `.sh` и `.py` из `scripts/` и `docker/`, без тестов, последний коммит раньше 01.08.2026, в коде, compose, workflow и тестах имя не встречается. 24 файла. Запуском не проверял: инструмент оператора может быть живым и без ссылок.

| Файл | Последний коммит | Упоминаний в документах |
|---|---|---|
| `docker/build/scripts/check_base_images_status.sh` | 2025-10-29 | 0 |
| `docker/build/scripts/delete_robot_state_publisher.sh` | 2026-07-27 | 1 |
| `docker/build/scripts/push_to_local_registry.sh` | 2026-07-27 | 2 |
| `docker/build/scripts/setup_buildx_with_apt_cache.sh` | 2025-10-26 | 0 |
| `docker/build/scripts/update_and_restart.sh` | 2025-10-26 | 4 |
| `docker/main/scripts/build_base_images.sh` | 2025-10-20 | 1 |
| `docker/main/scripts/switch_version.sh` | 2026-07-27 | 1 |
| `docker/scripts/power_help.sh` | 2025-10-10 | 1 |
| `docker/scripts/setup_can0.sh` | 2026-07-24 | 0 |
| `docker/vision/scripts/build_base_images.sh` | 2025-10-25 | 1 |
| `docker/vision/scripts/setup_lidar.sh` | 2025-10-25 | 1 |
| `docker/vision/scripts/switch_version.sh` | 2026-07-27 | 1 |
| `scripts/diagnostics/check_lidar_orientation.py` | 2026-07-24 | 2 |
| `scripts/diagnostics/diagnose_zenoh_port_conflict.sh` | 2026-01-17 | 2 |
| `scripts/maintenance/analyze_stl_meshes.py` | 2026-01-17 | 1 |
| `scripts/maintenance/audit_documentation.sh` | 2026-01-17 | 3 |
| `scripts/maintenance/generate_apriltags.py` | 2026-07-24 | 2 |
| `scripts/maintenance/reorganize_docs.sh` | 2026-01-17 | 1 |
| `scripts/md_to_pdf.py` | 2026-02-19 | 1 |
| `scripts/testing/check_aec.py` | 2026-02-19 | 1 |
| `scripts/testing/check_respeaker_devices.py` | 2026-02-19 | 1 |
| `scripts/utils/fix_renardo_synthdef_conflicts.py` | 2026-02-28 | 1 |
| `scripts/utils/view_wheel_front_right_filtered.py` | 2026-07-24 | 0 |
| `scripts/visualization/visualize_animations.py` | 2026-07-24 | 2 |

Ещё четыре без ссылок, но свежее: `scripts/ci/update-workflows.sh`, `scripts/ci/e2e/yts.py` (05.11.2026), `scripts/robot_dev/nav2_scan_drop_hist.sh`, `scripts/robot_dev/rtabmap_covariance_check.sh` (23.11.2026).

### 4.3. Сломано и на Humble

Карточка #6428: `scripts/music/live_dj/runs_random.sh` зовёт `diversity.py`, которого нет в контейнере; умолчание `scripts/robot_dev/hotpatch.sh` называет `rob_box_music`, которого нет в `/ws/install`; `scripts/e2e/e2e_avatar_mixed.sh` зовёт `ros2` без окружения.

### 4.4. Тесты, которые никто не запускает

Измерено: workflow называют тесты этих каталогов по одному файлу, и пяти имён среди них нет — `scripts/robot_dev/tests/test_hotpatch.sh`, `scripts/hil/tests/test_created_rm.sh`, `scripts/e2e/tests/test_gh_dispatch_and_start_from.sh`, `scripts/setup/tests/test_setup_chuangong_defaults.py`, `scripts/setup/tests/clean_os/`. Решение владельца 05.11.2026 есть: такие тесты прогнать по одному, живые подключить к CI, мёртвые удалить. `test_hotpatch.sh` прогнан 19.12.2026 (22 проверки на вершине ветки, 35 — с PR #6437; все зелёные) — подключить; остальные четыре не запускал — хозяева разделов.

---

## 5. `.github/workflows/**`

Измерено: 32 workflow в дереве, все запускались в декабре. GitHub помнит ещё два, которых в дереве нет: `G-Agent-Mode-Tests.yml` (последний прогон 15.08.2026) и `L-Build-On-Branch-Push.yml` (22.08.2026) — выключить в настройках репозитория. Хозяин раздела — Боцман.

| Что | Чем доказано | Когда |
|---|---|---|
| `python-version: '3.10'  # ROS Humble uses Python 3.10` — `G-Lint Code.yml:63,170,688,736`, `G-CC-Ref-Remote-Verify.yml:53` | по коду. В `G-Lint Code` на Python 3.10 идут четыре задачи: «Python Code Quality», «Offline Unit Tests», «Offline Unit Tests — tests/unit 1–4», «Repo Guards (lint)». Python робота на Lyrical — 3.14 | при переключении: 3.14. До него код ветки обязан жить на обоих |
| `runs-on: ubuntu-22.04` — девять задач в восьми workflow: `G-Bridge-Protocol-Drift`, `G-Check-Container-Status-Tests`, `G-Dialog-Core-Package`, `G-Dialog-Core-Pin-Guard`, `G-PR-Contract-Drift-Bot`, `G-Run Tests` ×2, `G-TTS-Provider-Tests`, `G-WebXR-gltf-verify` | по коду | при переключении: образ CI Lyrical или `ubuntu-24.04` |
| `G-Dialog-Core-Package.yml:12` — «3.10 — Python робота (ROS Humble)» в матрице | по коду | добавить 3.14, 3.10 снять после переключения — Баюн |
| `B-Build CI Image.yml:6-15` — правила тегов «пока develop и main на Humble» | по коду: в файле написано «пересмотреть» | при слиянии ветки в develop |
| Имена задач и ссылки «Unit Tests (ROS2 Humble)» в комментариях `G-Dialog-Core-Package`, `G-Dialog-Core-Pin-Guard`, `G-PR-Contract-Drift-Bot`, `G-TTS-Provider-Tests`, `G-Run Tests.yml:872` | по коду: задача уже называется «Unit Tests (ROS2 Lyrical)» | поправить текст |
| `L-Deploy and Verify.yml:190,217` — образы `*-humble-latest`, `voice-resources-humble-local` в комментариях | по коду | поправить текст |
| `L-Build Single Service.yml` — ветка образа `apriltag` | см. §3.2 | вместе с Dockerfile |

---

## 6. `src/**`

2760 файлов, 22 пакета.

### 6.1. Дубли

| Что | Чем доказано | Вопрос хозяину |
|---|---|---|
| **Копия ядра диалога.** `src/rob_box_core` (108 файлов из 108 равны пину), `rob_box_dialog` (369 из 373), `rob_box_dialog_host` (32 из 33), `rob_box_harness` (96 из 99), `rob_box_llm` (52 из 52), `rob_box_music` (136 из 138). Итого **793 из 803** файлов ядра `v0.7.187` лежат в проекте байт в байт; 9 расходятся, один есть только в ядре, один — только в проекте | измерено. Образы Sound и Vision ставят ядро пином (`rob-box-dialog-core @ git+…@v0.7.187` в пяти Dockerfile); `rob_box_dialog`, `rob_box_dialog_host`, `rob_box_harness`, `rob_box_llm`, `rob_box_music` не копирует ни один Dockerfile. По коду: `src/rob_box_core` копируют `docker/main/perception/Dockerfile:169` и `docker/main/teleop/Dockerfile:58`, а пина в Dockerfile Main нет — в образах Main ядро берётся из копии. `G-Lint Code.yml:710` перед частью тестов копии стирает | Баюн: нужна ли копия после переключения; если да — кто сверяет её с пином (девять расхождений уже есть) и почему Main берёт ядро не тем путём, что Sound |
| 19 файлов `src/rob_box_core/rob_box_core/dialog_msgs/*.msg` = `src/rob_box_dialog_msgs/msg/*.msg` | один blob | Баюн: копия сообщений в ядре — заглушка для тестов без ROS; сверку держит тест? |
| `src/rob_box_dialog/rob_box_dialog/waypoint_names.py` = `src/rob_box_mcp_tools/rob_box_mcp_tools/waypoint_names.py` | один blob | Баюн: один источник |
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

### 6.3. Пакеты без образа

| Пакет | Чем доказано | Вердикт |
|---|---|---|
| `src/rob_box_bringup` (11 файлов, `package.xml` — 15.05.2026) | измерено: ни один Dockerfile и ни один workflow пакет не называют; упоминание в коде одно — `scripts/lint/seam_allowlist.json` | решение владельца 05.11.2026 — оставить. На Lyrical пакет никто не собирал: при уборке проверить сборку или вернуть вопрос владельцу |
| `src/robot_sensor_hub_msg` (6 файлов, `package.xml` — 11.10.2025) | измерено: Dockerfile не копирует; имя читают два workflow, `scripts/testing/test_sensor_hub.py`, `rob_box_mcp_tools/topic_publish.py` | решение владельца 05.11.2026 — оставить; сборку под Lyrical не проверял |

### 6.4. Что робот говорит о себе

`src/rob_box_voice/dataset/robbox_voice_20251012_213913_qa.json:196` и `…_sentences.txt:124-125`: «Я работаю на ROS2 Humble с Ubuntu 24.04 ARM64». По коду: набор данных голоса от 12.10.2025; читает ли его что-то на роботе, не проверял. Баюн: если набор попадает в ответы — поправить при переключении.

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
- **Конфиги, читаемые каталогом** (`docker/*/config/**`, сцены, образцы) разобраны выборочно: файл в смонтированном каталоге может не читать ни один узел, и поиском по имени это не видно.
- **Одинаковые имена в двух каталогах** поиск не различает: `led_node.yaml` и `sound_node.yaml` сперва вышли «никто не читает», хотя файл запуска называет их по имени. Из-за этого в §3.2 попали только файлы, чьи имена я проверил отдельным поиском.
- **Содержимое документов** не читал: счёт строк со словом Humble не отличает устаревшую команду от рассказа об истории.
- **Штатное в Lyrical вместо нашего** (Zenoh, сервер следования, монитор столкновений) — отдельные задачи A, C1, C2; здесь их нет.
- **`tools/`, `host/`, `tests/`, `sound_pack/`** как разделы не разбирались — только следы Humble.
- **Размер истории git** не мерил.

## 10. Порядок, если опись принята

1. До переключения робота: рабочие строки из §4.1 (идёт), runbook и руководства из §7.
2. В день переключения: умолчания `humble` в скриптах (§4.1), CI на Python 3.14 (§5), `.env.example`, точка входа документации.
3. После первого запуска на Lyrical: `docker/base/vendor` (22 МБ), судьба восьми патчей Nav2 и их тестов, `.planning/`, мёртвое из §3.2 и §4.2 — каждый хозяин своим PR.
4. По мере проверки на стенде: обходы из §6.2, по одному.
5. Отдельным решением владельца: копия ядра в `src/` (§6.1), `rob_box_bringup`, `.vscode`.
