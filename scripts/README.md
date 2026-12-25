# Скрипты

Здесь то, что запускают люди, workflow и таймеры на платах. Зачем нужен скрипт и как его звать, написано в шапке самого
файла. Новый скрипт кладите в каталог по назначению, в корень `scripts/` — нет. Новый каталог — новая строка в таблице,
её сверяет `tests/unit/docs/test_scripts_readme.py`.

| Каталог | Что там | С чего начать |
|---|---|---|
| [`build/`](build/) | Сборка образов на своей машине тем же путём, что в CI: `make build SERVICE=…` | `build.py` |
| [`ci/`](ci/) | Что зовут workflow: матрица сборки, проверки образов и плат. В `e2e/` — голосовой прогон на роботе | `run_workflow_job.py` — прогнать задание CI у себя, `e2e/README.md` |
| [`deploy/`](deploy/) | Что выкатка запускает на платах: замки, скачивание образов, подъём только изменившихся контейнеров | `up_changed.sh` |
| [`dev/`](dev/) | PR, push и запуск workflow через REST, когда `gh` отвечает ошибкой | `gh-pr-create-via-gh-api.sh`, `push-via-gh-api.sh`, `gh-workflow-dispatch.sh` |
| [`diagnostics/`](diagnostics/) | Wi-Fi, шина CAN, батарея, питание Main Pi, профиль узла Python, битые ссылки в документах | `wifi_link_check.py`, `vesc_can_plot.py`, `pyspy_profile.sh`, `check_links.py` |
| [`dialog/`](dialog/) | Диалог без робота: сухой стенд, сухой марафон, счёт сбоев по журналу, замер понимания | `dry_marathon.py` |
| [`dialogue/`](dialogue/) | Консоль: поговорить с диалогом робота с клавиатуры | `README.md`, `run.ps1`, `run.sh` |
| [`docs/`](docs/) | Проверка свода решений владельца и оглавление к нему | `shifu_decisions_tags.py` |
| [`e2e/`](e2e/) | Ночной голосовой марафон: из чего собран, запуск, архив записей | `gen_night_marathon.py`, `run_night_marathon.sh` |
| [`hil/`](hil/) | Стенд: программы робота на настоящей плате, а мир и датчики — из Gazebo | `hil.sh` |
| [`lint/`](lint/) | Сторожа репозитория, их гоняет `G: Lint Code` | `doc_paths_check.py`, `cc_budget.py` |
| [`maintenance/`](maintenance/) | Базы лиц и голосов, часы плат, команды `rb…` для терминала, размеченные сцены с людьми | `face_store_admin.py`, `speaker_db_admin.py`, `scene_set/README.md` |
| [`monitoring/`](monitoring/) | Слепок платы одной командой и сторож старта Vision Pi. Как читать слепок — [runbook](../docs/runbooks/board-not-responding.md) | `board_snapshot.sh` |
| [`music/`](music/) | Библиотеки партитур и сэмплов, громкость, замеры живого сета | `build_score_library.py`, `live_dj/README.md` |
| [`nav2/`](nav2/) | Проверка образа `nav2` без робота | `controller_image_check/README.md` |
| [`observability/`](observability/) | Сбои диалога по журналам из Loki и карточка «чего просили, а робот не смог». Порядок — [runbook](../docs/runbooks/log-watch.md) | `log_watch.py`, `log_card.py` |
| [`quest/`](quest/) | Консоль оператора: шлюз между роботом и площадкой, проверки после выкатки, замеры остановки. Порядок — [runbook](../docs/runbooks/quest-site-probe.md) | `render_site_gateway.py`, `site_trial_checks.py` |
| [`research/`](research/) | Замеры моделей на размеченных наборах | `jev_eval.py`, `music_eval.py` |
| [`robot_dev/`](robot_dev/) | Работа с живым роботом: код в контейнер без сборки, фраза голосом или в диалог, проверки до и после выкатки | `hotpatch.sh`, `say.sh`, `inject.sh`, `deploy_gate.py`, `tgsend.sh` |
| [`scan3d/`](scan3d/) | Облако точек и план комнаты из записи OAK-D, считает на ПК | `build_cloud.py` |
| [`setup/`](setup/) | Настройка платы с нуля | `setup_node.sh` |
| [`station/`](station/) | Осмотр колонки, на которую ставят чат робота. Только чтение | `inventory.sh` |
| [`stt/`](stt/) | Как распознавание слышит слово «ТАРС» с микрофона шлема | `tars_stats.py` |
| [`studio/`](studio/) | Доступ студии к платам и сборочной машине, только чтение. Порядок — [runbook](../docs/runbooks/studio-ro-access.md) | `install_ro_key.sh` |
| [`telegram/`](telegram/) | Студия и канал @robbox_project: посты, картинки, ролики | `channel_post.py`, `studio_install.sh` |
| [`testing/`](testing/) | Проверки конфигов и голосового прогона для CI, установка ядра диалога | `install_dialog_core.sh` |
| [`tts_bench/`](tts_bench/) | Паузы между кусками речи при синтезе | `README.md` |
| [`voice_bench/`](voice_bench/) | Насколько точно робот понимает голосовые команды: прогон и оценка внутри контейнера `voice-assistant` | `run_bench.py`, `score.py` |

Правила для скриптов и остального кода — в [AGENTS.md](../AGENTS.md).
