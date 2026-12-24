# syntax=docker/dockerfile:1.7
# Консоль Meta Quest (WebXR) площадки — образ `quest` (ADR-0027, ADR-0178).
#
# Образ нужен только площадке: на роботе консоли нет с 15.12.2026 (#5848, `site_only` в docker/build-manifest.yaml).
# Собирает его scripts/ci/build_site_image.py под linux/amd64 (руками или «L: Build Site Image»), запускает
# docker/site/compose.site.yaml. До 21.12.2026 файлы лежали в docker/sound/ (консоль жила на Sound Pi).
#
# Лёгкий runtime поверх ros2-zenoh базы (НЕ voice-assistant):
#   - Stage 1 (builder): node:20-alpine собирает webxr_client (Vite).
#   - Stage 1.5: caddy:2-alpine даёт бинарь caddy (~45 MB, offline-safe).
#   - Stage 2 (runtime): rob_box_base:ros2-zenoh-<дистрибутив> + apt ros-* пакеты
#     (ament_cmake/rosidl/audio_common_msgs/std/sensor/geometry/nav-msgs)
#     + pip aiohttp/msgpack/opencv-python-headless + pip ядро диалога
#     rob-box-dialog-core по пину (rob_box_core, #4932) + colcon build
#     rob_box_supervisor + rob_box_nav_common + rob_box_quest.
#
# ARCH-quest (#2278): раньше образ наследовался от voice-assistant (RUNTIME_IMAGE) и тянул ~10 GB
# pytorch/Renardo/vosk. rob_box_quest нужен только rclpy + aiohttp + msgpack + opencv-python-headless +
# caddy-бинарь — всё это есть в ros2-zenoh базе (ros:<дистрибутив>-ros-base + rmw_zenoh_cpp) либо ставится парой
# строк apt/pip. Итоговый образ — сотни мегабайт, а не ~10 GB.
#
# Источники истины:
#   - docs/adr/0027-meta-quest-ar-control.md §4.1, §4.5; docs/adr/0178-quest-console-as-site-service.md
#   - docs/architecture/meta-quest-api.md §1, §3
#   - docker/base/Dockerfile.ros2-zenoh (база)
#   - docker/sound/supervisor/Dockerfile (паттерн COPY-этапов)
#   - docs/development/DOCKER_STANDARDS.md (нет COPY config/, нет COPY scripts/)

ARG BUILDER_IMAGE=node:20-alpine
# Caddy binary provider: caddy:2-alpine уже содержит /usr/sbin/caddy.
# Его COPY в runtime layer — не apk add (dl-cdn на Katana отрезан,
# см. raw-evidence #32894150667). Бинарь ~45 MB, кешируется отдельно.
ARG CADDY_BUILDER=caddy:2-alpine
# Runtime: rob_box_base:ros2-zenoh-<дистрибутив> — лёгкая база (ros:<дистрибутив>-ros-base
# + rmw_zenoh_cpp). /opt/ros/${ROS_DISTRO}/setup.sh и rclpy здесь уже есть
# (нужны quest_node для publish Twist / subscribe LaserScan, Odometry).
ARG BASE_IMAGE=ghcr.io/krikz/rob_box_base:ros2-zenoh-${ROS_DISTRO:-lyrical}

# ============================================================
# Stage 1: Vite build webxr_client
# ============================================================
# Общий образ ROS-сообщений (docker/msgs/Dockerfile): src/rob_box_*_msgs
# компилируются ОДИН раз за прогон, а не в каждом образе (rosidl под qemu —
# 4-14 минут на пакет). Тег по хэшу пакетов вычисляет gen_build_matrix.py и
# передаёт build-arg'ом; без него сборка падает сразу на имени образа.
ARG MSGS_IMAGE=MSGS_IMAGE-build-arg-is-required
FROM ${MSGS_IMAGE} AS msgs

FROM ${BUILDER_IMAGE} AS webxr-builder

WORKDIR /build

# Сначала package*.json — слой зависимостей кешируется отдельно.
COPY src/rob_box_quest/webxr_client/package*.json ./

# Исходники клиента. Если на момент сборки путь отсутствует — build
# упадёт на этом COPY с понятной ошибкой; это сигнал зависимости от
# Phase 1.5 (см.комментарий выше), не silent degradation (ADR-0018).
COPY src/rob_box_quest/webxr_client/ ./

RUN npm ci --no-audit --no-fund \
 && npm run build

# ============================================================
# Stage 1.5: extract caddy binary from caddy:2-alpine (offline-safe)
# ============================================================
FROM ${CADDY_BUILDER} AS caddy-builder

# ============================================================
# Stage 2: Runtime — rob_box_base:ros2-zenoh + ros-* apt deps + pip aiohttp
# ============================================================
FROM ${BASE_IMAGE}

# ARG обязательно переобъявить в новом FROM — иначе ${ROS_DISTRO} пустой
# и '/opt/ros//setup.sh' не находится (raw-evidence #32899426873 step:25).
ARG ROS_DISTRO=lyrical

# Katana (build-машина): прямого доступа к apt-репозиториям нет — как и
# dl-cdn (alpine), прямые запросы дают "GPG error: ... At least one invalid
# signature" (run #34387765562). Поэтому apt идёт через локальный
# apt-cacher-ng (APT_PROXY=http://host.docker.internal:3142) — тот же паттерн,
# что в docker/base/Dockerfile.ros2-zenoh. Билд-аргумент APT_PROXY передаётся
# из workflow (build-quest / case quest). 02proxy удаляем после apt — не
# тащим прокси-конфиг в рантайм (как делает base).
ARG APT_PROXY=""
RUN if [ -n "$APT_PROXY" ]; then \
        PROXY_HOST=$(echo "$APT_PROXY" | sed 's|.*://\([^:/]*\).*|\1|'); \
        PROXY_PORT=$(echo "$APT_PROXY" | sed 's|.*://[^:]*:\([0-9]*\).*|\1|'); \
        echo "🔍 Checking proxy availability at $PROXY_HOST:$PROXY_PORT..."; \
        if timeout 5 bash -c "cat < /dev/null > /dev/tcp/$PROXY_HOST/$PROXY_PORT" 2>/dev/null; then \
            echo "Acquire::http::Proxy \"$APT_PROXY\";" > /etc/apt/apt.conf.d/02proxy; \
            echo "Acquire::http::Timeout \"10\";" >> /etc/apt/apt.conf.d/02proxy; \
            echo "Acquire::Retries \"3\";" >> /etc/apt/apt.conf.d/02proxy; \
            # Pipeline-Depth 0 обязателен под qemu: с включённым
            # конвейером (по умолчанию 10 и у apt, и у apt-cacher-ng)
            # метод apt зависает намертво. Поймано 21.09.2026 на katana:
            # apt-get висел 68 минут с НУЛЁМ секунд CPU, два сокета к
            # прокси в CLOSE-WAIT с Recv-Q=1, процесс
            # qemu-binfmt/aarch64 /usr/lib/apt/methods/store — живой, но
            # ничего не делает.
            echo "Acquire::http::Pipeline-Depth \"0\";" >> /etc/apt/apt.conf.d/02proxy; \
            echo "✅ Using APT proxy: $APT_PROXY"; \
        else \
            echo "⚠️  APT proxy not accessible, will use direct connection"; \
        fi \
    fi

# ARCH-quest (#2278): ставим ТОЛЬКО нужные apt-пакеты поверх
# ros2-zenoh базы. ros2-zenoh = ros:<дистрибутив>-ros-base + rmw_zenoh_cpp, поэтому
# rclpy + zenoh-транспорт уже есть. Не ставим:
#   - pytorch / renardo / vosk / silero / resemblyzer / supercollider / etc.
#     Всё это нужно только voice-assistant (TTS/STT/LED-анимации), но НЕ
#     rob_box_quest (чистый WSS-bridge с publish Twist / sub LaserScan).
#   - python3-opencv из apt (4.5.4): ломается на pip numpy 2.x
#     (`ImportError: numpy.core.multiarray failed to import` — issue, см. ниже).
#
# Что ставим:
#   1. openssl — для self-signed TLS в start_quest.sh.
#   2. curl, ca-certificates — healthcheck и HTTPS-запросы.
#   3. libgl1, libglib2.0-0 — opencv-python-headless wheel для arm64
#      (pip-cv2) линкуется с libGL.so.1; на минимальной Ubuntu-base без
#      этого imencode падает `libGL.so.1: cannot open shared object file`.
#   4. ros-lyrical-{ament-cmake,rosidl-default-generators,rosidl-default-runtime}
#      — нужны для colcon-сборки rob_box_supervisor_msgs (ament_cmake пакет,
#      IDL генерируется rosidl). Без них colcon build supervisor_msgs падает
#      `Could not find ament_cmake`.
#   5. ros-lyrical-{std-msgs,sensor-msgs,geometry-msgs,nav-msgs,builtin-interfaces}
#      — rosidl-зависимости rob_box_supervisor_msgs (CMakeLists.txt) +
#      exec_depend rob_box_quest. Без них find_package(...) в CMake или
#      rclpy-импорт в quest_node падают ModuleNotFoundError.
#   6. ros-lyrical-audio-common-msgs — quest_node импортирует
#      `from audio_common_msgs.msg import AudioData` (для /avatar/voice_in).
#      Есть в apt (поиск `apt-cache show ros-lyrical-audio-common-msgs`),
#      версия 0.4.0. apt быстрее git clone + colcon build.
#   7. ros-lyrical-nav2-msgs (issue #3151) — action NavigateToPose для nav-цели
#      из VR (rob_box_quest/nav2_goal.py). Импорт ленивый: без пакета нода
#      жива, но nav_goal отвечает nack nav2_unavailable. Тот же apt-пакет
#      уже ставят docker/main/nav2 и docker/sound/voice_base.
RUN apt-get update -qq \
 && DEBIAN_FRONTEND=noninteractive apt-get dist-upgrade -y \
 && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      openssl \
      curl \
      ca-certificates \
      libgl1 \
      libglib2.0-0 \
      ros-${ROS_DISTRO}-ament-cmake \
      ros-${ROS_DISTRO}-rosidl-default-generators \
      ros-${ROS_DISTRO}-rosidl-default-runtime \
      ros-${ROS_DISTRO}-builtin-interfaces \
      ros-${ROS_DISTRO}-std-msgs \
      ros-${ROS_DISTRO}-sensor-msgs \
      ros-${ROS_DISTRO}-geometry-msgs \
      ros-${ROS_DISTRO}-nav-msgs \
      ros-${ROS_DISTRO}-audio-common-msgs \
      ros-${ROS_DISTRO}-nav2-msgs \
 && rm -rf /var/lib/apt/lists/* \
 && rm -f /etc/apt/apt.conf.d/02proxy

# Python runtime-deps — в окружении /opt/robbox-venv поверх системного Python (#6302). Окружение несёт база
# ros2-zenoh (docker/base/Dockerfile.ros2-zenoh, #6378; страж — tests/unit/docker/test_base_python_venv.py): python3 и
# pip3 в PATH — из него, apt python3-venv тоже там. База на Lyrical — Ubuntu 26.04 (Resolute): системный Python там
# «externally managed» (PEP 668), и первая сборка консоли упала на `pip3 install --upgrade pip` (katana, 19.12.2026:
# «externally-managed-environment»); с --break-system-packages pip упирается в модули Debian без RECORD — их нельзя
# ни обновить, ни заменить («uninstall-no-record-file», так падал CI-образ, #6355). Окружение с
# --system-site-packages видит ROS, numpy и colcon из Debian, а pip ставит только в него.
# colcon ниже зовётся интерпретатором окружения, поэтому `ros2 run rob_box_quest quest_node` стартует тоже им и
# видит эти пакеты.
#   - aiohttp>=3.9: WS-сервер в ws_server.py (использует asyncio + WebSocket).
#   - msgpack: rob_box_core.bridge_protocol + rob_box_quest.protocol.topics.
#   - opencv-python-headless (>=4.8, колесо abi3): camera_rear JPEG (numpy → cv2.imencode) +
#     depth_compressed_to_jpeg + occupancy.png. numpy остаётся системным (Resolute: 2.3.5, против него собраны
#     пакеты ROS): колесу хватает numpy>=2, своего оно в окружение не ставит.
# Слой сверяет и то, и другое: pip идёт в окружение базы (иначе база его потеряла — сборка падает здесь, а не узел на
# старте) и numpy остался системным. pip3 --no-cache-dir — экономия места (apt уже почистил apt lists).
RUN pip3 install --no-cache-dir --retries 5 --timeout 300 \
      "aiohttp>=3.9.1,<4.0" \
      "msgpack>=1.0.0" \
      "opencv-python-headless>=4.8.0" \
 && python3 -c "import sys, numpy; assert sys.prefix == '/opt/robbox-venv', sys.prefix; assert numpy.__file__.startswith('/usr/lib/python3/dist-packages/'), numpy.__file__"

# Ядро диалога из публичного пакета (ADR-0167 Ш3, #4932 шаг 2): rob_box_core ставится pip'ом по тегу — тем же, что у
# voice-assistant и telegram-bot (равенство пинов сверяет tests/unit/docker/test_dialog_core_pin_agreement.py), — а не
# colcon'ом из копии src/rob_box_core. Модули ложатся в site-packages окружения; quest_node и кодек супервизора берут
# оттуда bridge_protocol, speech_segmentation, speech_client, voice_state, avatar_command, speaker_wire. Подъём пина —
# одной строкой во всех Dockerfile сразу; кеш слоя сбрасывает сама смена строки.
#
# Свежий pip отдельным слоем (#4940: pip 22 базы Humble не читал имя из PEP 621) здесь не нужен: в окружении —
# pip Resolute, он метаданные ядра и direct-URL понимает.
RUN pip3 install --no-cache-dir \
    "rob-box-dialog-core @ git+https://github.com/krikz/rob_box_dialog_core@v0.7.245"

# IDL-пакеты rob_box_supervisor_msgs и rob_box_dialog_msgs — готовые из общего
# образа msgs (stage `msgs` в шапке), а не компиляцией здесь. Нужны оба:
# #2089 — quest_node импортирует ExecuteCommand/Command, без них restart loop;
# ADR-0150 PR-2 (#3687) — подписка на типизированный SpeakerResult.
WORKDIR /ws
COPY --from=msgs /ws/install /ws/install

# Копируем caddy binary из caddy:2-alpine (45 MB, оффлайн-safe).
# Положим в /usr/local/bin — в PATH у root в Ubuntu он есть.
COPY --from=caddy-builder /usr/bin/caddy /usr/local/bin/caddy

# Статика WebXR-клиента из node-builder
COPY --from=webxr-builder /build/dist /srv/quest_static

# ============================================================
# Сборка rob_box_quest (ament_python) — образец supervisor/Dockerfile
# ============================================================
# /ws/src в ros2-zenoh базе НЕ существует (это ros:<дистрибутив>-ros-base без
# colcon-workspace). Создаём заранее, иначе COPY на /ws/src/... упадёт
# "no such file or directory". voice_assistant/Dockerfile делает это в
# WORKDIR+RUN mkdir -p в самом начале — мы следуем тому же паттерну.
WORKDIR /ws
RUN mkdir -p \
      src/rob_box_supervisor_msgs \
      src/rob_box_dialog_msgs \
      src/rob_box_supervisor \
      src/rob_box_nav_common \
      src/rob_box_quest

# Issue #2081 (регрессия quest: ModuleNotFoundError rob_box_core.avatar_command): rob_box_core брался из
# закешированного слоя чужого образа и отставал от кода. С #4932 ядро — пакет пина (pip выше), тот же тег, что у
# voice-assistant: копии src/rob_box_core в образе нет, и отстать ей не от чего.
#
# Issue #2089 (регрессия quest restart loop v2: ModuleNotFoundError
# rob_box_supervisor_msgs): rob_box_quest.quest_node импортирует
#   from rob_box_supervisor_msgs.srv import ExecuteCommand
#   from rob_box_supervisor_msgs.msg import Command
# (Bridge.execute(Command), issue #2002, ADR-0051 §2.1). Пакет — ament_cmake;
# если его нет в /ws/install quest image — quest падает на старте с
# ModuleNotFoundError → Restarting loop. ros2-zenoh база supervisor_msgs НЕ
# содержит (это не voice-assistant), поэтому /ws/install с ним явно
# копируется из общего образа msgs (собран из того же коммита, что и quest)
# — никаких "унаследуется из base" трюков.
# Шаг 0: IDL-пакеты пришли готовыми из общего образа msgs выше.

# Шаг 1: package.xml + setup.py + setup.cfg (структура, кешируется)
COPY src/rob_box_quest/package.xml /ws/src/rob_box_quest/
COPY src/rob_box_quest/setup.py   /ws/src/rob_box_quest/
COPY src/rob_box_quest/setup.cfg  /ws/src/rob_box_quest/

# Issue #5559: quest_node читает /avatar/state кодеком супервизора
#   from rob_box_supervisor.core.state import payload_from_ros_string, unpack
# (единственный кодек, AV-14). Пакета в образе не было: импорт стоял внутри
# try/except с журналом уровня DEBUG, состояние молча отбрасывалось, и шлем не
# получал ни режима, ни владельцев руля и голоса — панель режимов была
# заблокирована. Пакет — чистый Python (кодек тянет только msgpack, он в базе).
# Паттерн COPY — как в docker/sound/telegram_bot/Dockerfile (#5053).
COPY src/rob_box_supervisor/package.xml /ws/src/rob_box_supervisor/
COPY src/rob_box_supervisor/setup.py   /ws/src/rob_box_supervisor/
COPY src/rob_box_supervisor/setup.cfg  /ws/src/rob_box_supervisor/
COPY src/rob_box_supervisor/resource   /ws/src/rob_box_supervisor/resource

# «СТОП» и «ОТМЕНА» мостика останавливают и чужую поездку (robot_halt.py): общий «стой» для целей Nav2 — motion_halt,
# тот же, что у голоса (#7002). Пакет — чистый Python; tf2_ros ему нужен только в tf_lookup, консоль его не берёт.
COPY src/rob_box_nav_common/package.xml /ws/src/rob_box_nav_common/
COPY src/rob_box_nav_common/setup.py   /ws/src/rob_box_nav_common/
COPY src/rob_box_nav_common/setup.cfg  /ws/src/rob_box_nav_common/
COPY src/rob_box_nav_common/resource   /ws/src/rob_box_nav_common/resource

# Шаг 2: ament_index marker. setup.py ищет ФАЙЛ 'resource/<package_name>'
# (data_files copy), не директорию (raw-evidence #32900725289 step:25:
# error: can't copy 'resource/rob_box_quest': doesn't exist or not a regular file).
# Образец — src/rob_box_supervisor/resource/rob_box_supervisor (0 байт).
COPY src/rob_box_quest/resource/rob_box_quest /ws/src/rob_box_quest/resource/rob_box_quest

# Шаг 3: исходный код Python (самый горячий слой, последний)
COPY src/rob_box_quest/rob_box_quest /ws/src/rob_box_quest/rob_box_quest
# Issue #5559: кодек /avatar/state.
COPY src/rob_box_supervisor/rob_box_supervisor /ws/src/rob_box_supervisor/rob_box_supervisor
COPY src/rob_box_nav_common/rob_box_nav_common /ws/src/rob_box_nav_common/rob_box_nav_common

# Шаг 4: сборка трёх пакетов. IDL-пакеты лежат в /ws/install (Шаг 0), но не в src —
# окружение для них даёт source; ядро (rob_box_core) — пакет пина в site-packages, colcon его не собирает.
# ARCH-quest (#2278): лёгкая сборка поверх ros2-zenoh (~250 MB base), без
# тяжёлого pytorch/renardo/vosk-слоя — только pure-Python, ~30-60 сек.
# WORKDIR=/ws обязателен — colcon ищет пакеты в $PWD/src.
# colcon — интерпретатором окружения (`python3 -m colcon`, а не /usr/bin/colcon): строку запуска узла
# (`#!…/python3` в install/…/lib/rob_box_quest/quest_node) setuptools берёт от того, кто собирает. Соберёт системный
# Python — `ros2 run` поднимет узел им, без пакетов окружения: ModuleNotFoundError aiohttp на старте (#6302).
# Последняя строка слоя это и сверяет.
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
 && . /ws/install/setup.sh \
 && python3 -m colcon build \
        --packages-select rob_box_supervisor rob_box_nav_common rob_box_quest \
        --cmake-args -DCMAKE_BUILD_TYPE=Release \
 && head -n 1 /ws/install/rob_box_quest/lib/rob_box_quest/quest_node | grep -q '^#!/opt/robbox-venv/bin/python'

# Caddyfile + entry-script
COPY docker/site/quest/Caddyfile               /etc/caddy/Caddyfile
COPY docker/site/quest/scripts/start_quest.sh  /scripts/start_quest.sh
RUN chmod +x /scripts/start_quest.sh

# /etc/caddy — rob_box_base:ros2-zenoh (ros:<дистрибутив>-ros-base) его НЕ
# содержит, но COPY /etc/caddy/Caddyfile автоматически создаст родительскую
# директорию. start_quest.sh пишет серты в /certs (volume).

# certs будут создаваться в /certs при первом старте контейнера.
# Pre-create чтобы том сразу был доступен и start_quest.sh не падал,
# если стартует первым.
RUN mkdir -p /certs

EXPOSE 8443

# ENTRYPOINT намеренно НЕ устанавливаем. compose.yaml даёт:
#   command: ["/ros_scripts/ros_with_namespace.sh", "/bin/bash",
#             "/scripts/start_quest.sh"]
# Docker правила: exec-form ENTRYPOINT делает его аргументами к command
# (т.е. start_quest.sh /ros_scripts/... — args игнорятся). Без ENTRYPOINT
# command работает напрямую: ros_with_namespace.sh → bash → start_quest.sh.
# Raw-evidence: Vision Pi #32900725289+ logs показали только start_quest.sh
# echo без единого "Robot ID:" от ros_with_namespace.sh.

# Отпечаток входов образа (#6302). SOURCE_HASH считает scripts/build/build.py по группам source_hash записи quest в
# docker/build-manifest.yaml: всё, что этот Dockerfile берёт из контекста, сам Dockerfile, образ сообщений и база
# (полноту сверяет tests/unit/docker/test_quest_fingerprint.py). Шаг выкатки «консоль следует за чекаутом»
# (scripts/deploy/site_console_follow.py) считает тот же отпечаток по чекауту и сравнивает с меткой работающей
# консоли: равны — консоль та же по содержимому, образа под новый коммит не нужно. Нет метки или она пустая — образ
# тем же не считается. Аргументы объявлены последними: смена отпечатка меняет только метки, слои выше берутся из кеша.
ARG SOURCE_HASH=""
ARG MSGS_IMAGE
LABEL rob-box.source-hash="${SOURCE_HASH}" \
      rob-box.ros-distro="${ROS_DISTRO}" \
      rob-box.msgs-image="${MSGS_IMAGE}"
