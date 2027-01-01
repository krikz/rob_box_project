# Dockerfile для Voice Assistant System
# AI голосовой ассистент с интеграцией LED анимаций
#
# Компоненты:
#   - rob_box_voice: голосовой ассистент (AudioNode, STTNode, TTSNode, DialogueNode, LEDNode, SoundNode)
#
# Hardware:
#   - ReSpeaker Mic Array v2.0 (USB, 4 микрофона, 12× RGB LED)
#   - Sound card WM8960 (3.5mm jack для TTS output)
#   - NeoPixel LED матрицы (через led_matrix_compositor)
ARG BASE_IMAGE=ghcr.io/krikz/rob_box:voice-base-lyrical-latest
# Issue #2314 (devops, raw-evidence): после deploy z-{e2e}/test-round-387
# quest_node падал с `ModuleNotFoundError: rob_box_core.avatar_command`.
# Root cause: SOURCE_HASH в L-Build Pi Services.yml не покрывал
# src/rob_box_core → слой `COPY src/rob_box_core/rob_box_core`
# не инвалидировался при правках rob_box_core → avatar_command.py
# не доезжал до image. Лечение SOURCE_HASH сделано в том же PR.
# Этот ARG BUILD_VERSION — независимая страховка: bump'аем при изменениях
# app-layer'а, чтобы buildx cache не переиспользовал старые слои при
# изменениях базового образа или в случае любого другого непредвиденного
# cache hit. Согласовано с supervisor/Dockerfile (там уже bump по дате).
ARG BUILD_VERSION=2026-09-09-core-cache-fix

# Общий образ ROS-сообщений (docker/msgs/Dockerfile): src/rob_box_*_msgs
# компилируются ОДИН раз за прогон, а не в каждом образе (rosidl под qemu —
# 4-14 минут на пакет). Тег по хэшу пакетов вычисляет gen_build_matrix.py и
# передаёт build-arg'ом; без него сборка падает сразу на имени образа.
ARG MSGS_IMAGE=MSGS_IMAGE-build-arg-is-required
FROM ${MSGS_IMAGE} AS msgs

# Голосовой движок CHIMERA (#5492, ADR-0175): статический CLI из закреплённого SHA.
# Стадия идёт на платформе сборочной машины, не под qemu, и кросс-компилирует под цель образа:
# musl-цель несёт свой crt и линкуется rust-lld, внешний gcc под arm64 не нужен (на ПК 69 с).
# Исходники лежат в /opt/chimera/src не случайно: путь к словарю CLI зашивает при сборке как
# <исходники>/crates/chimera-cli/../../public/data. В образе по этому пути лежит ссылка на
# /opt/chimera/data, а каталог crates/chimera-cli пуст и нужен только чтобы «..» разрешались.
# CHIMERA_SHA — тот же, что PINNED_SHA в rob_box_mcp_tools/chimera_host/invoke.py (тест держит).
# Поверх него ложится наша заплата движка: быстрый рендер --fast, без него хор и речь Химеры на
# Sound Pi считаются вчетверо дольше (#5542). Заплату и её тесты держит станция — репозиторий
# rob_box_station, tools/chimera_live/engine.patch; здесь — его коммит и sha256 файла. Ещё две заплаты — свои,
# подробно — в их шапках: звери Химеры поют мелодию по событиям (render creature-score, #5542) и речь отдаётся по мере
# счёта (render speech -, #5492).
FROM --platform=$BUILDPLATFORM rust:1.100.1 AS chimera
ARG TARGETARCH
ARG CHIMERA_SHA=caf270abf893bdc63f6342059d4468f754edf5c6
ARG ENGINE_PATCH_COMMIT=9298780f9a71de21ec60c30e2c13af0cfdcc8701
ARG ENGINE_PATCH_SHA256=368a3cf511fbd5b35b372e3b8abf6c190770ed385b4dc74fc562d7cdddd10708
WORKDIR /opt/chimera/src
COPY docker/sound/voice_assistant/chimera_creature_score.patch /tmp/creature_score.patch
COPY docker/sound/voice_assistant/chimera_speech_stream.patch /tmp/speech_stream.patch
RUN case "${TARGETARCH}" in \
        arm64) target=aarch64-unknown-linux-musl ;; \
        amd64) target=x86_64-unknown-linux-musl ;; \
        *) echo "CHIMERA: нет цели сборки для ${TARGETARCH}" >&2; exit 1 ;; \
    esac \
    && rustup target add "${target}" \
    && git init -q . \
    && git remote add origin https://github.com/jamesondh/chimera-vocal-synth \
    && git fetch -q --depth 1 origin "${CHIMERA_SHA}" \
    && git checkout -q FETCH_HEAD \
    && test "$(git rev-parse HEAD)" = "${CHIMERA_SHA}" \
    && curl -fsSL --retry 3 -o /tmp/engine.patch \
        "https://raw.githubusercontent.com/krikz/rob_box_station/${ENGINE_PATCH_COMMIT}/tools/chimera_live/engine.patch" \
    && printf '%s  /tmp/engine.patch\n' "${ENGINE_PATCH_SHA256}" > /tmp/engine.patch.sha256 \
    && sha256sum -c /tmp/engine.patch.sha256 \
    && git apply /tmp/engine.patch /tmp/creature_score.patch /tmp/speech_stream.patch \
    && RUSTFLAGS="-C linker=rust-lld" cargo build --release --locked -p chimera-cli --target "${target}" \
    && mkdir -p /out/data /out/src/crates/chimera-cli /out/src/public \
    && cp "target/${target}/release/chimera" /out/chimera \
    && cp public/data/cmudict.txt.gz public/data/mandarin.txt.gz /out/data/ \
    && cp LICENSE /out/LICENSE.upstream \
    && cp public/data/CMUDICT-LICENSE.txt public/data/MANDARIN-PINYIN-LICENSE.txt /out/data/ \
    && ln -s ../../data /out/src/public/data \
    && printf '%s\n' "${CHIMERA_SHA}" > /out/SOURCE_SHA

# Тренер (#7602): программа watch из krikz/sensorio считает приседания по наклону бедра - теми же словами, что приложение с датчиками.
# Собирается, как Химера: на сборочной машине, одним файлом без зависимостей, под цель образа.
FROM --platform=$BUILDPLATFORM rust:1.100.1 AS sensorio
ARG TARGETARCH
ARG SENSORIO_SHA=58b5f0552483acf4ac08e1e164aa7b6a8e2f5b01
WORKDIR /src
RUN case "${TARGETARCH}" in \
        arm64) target=aarch64-unknown-linux-musl ;; \
        amd64) target=x86_64-unknown-linux-musl ;; \
        *) echo "sensorio: нет цели сборки для ${TARGETARCH}" >&2; exit 1 ;; \
    esac \
    && rustup target add "${target}" \
    && git init -q . \
    && git remote add origin https://github.com/krikz/sensorio \
    && git fetch -q --depth 1 origin "${SENSORIO_SHA}" \
    && git checkout -q FETCH_HEAD \
    && test "$(git rev-parse HEAD)" = "${SENSORIO_SHA}" \
    && cd core \
    && RUSTFLAGS="-C linker=rust-lld" cargo build --release --locked -p sensorio-phone --bin watch --target "${target}" \
    && mkdir /out \
    && cp "target/${target}/release/watch" /out/watch

FROM ${BASE_IMAGE}

ARG ROS_DISTRO=lyrical

# Метаданные
LABEL org.opencontainers.image.title="Voice Assistant System for Vision Pi"
LABEL org.opencontainers.image.description="AI voice assistant with ReSpeaker"
LABEL org.opencontainers.image.source="https://github.com/krikz/rob_box_project"

# Тяжёлые зависимости, Python runtime, STT/TTS модели, ReSpeaker drivers и
# audio_common_msgs (apt, #6408) уже в voice-base. Здесь остаётся только app-layer.

# Renardo sample packs вынесены в отдельный voice-resources image.
# Это не инвалидирует app-layer при изменениях исходников voice/animations.

# Рабочая директория
WORKDIR /ws
RUN mkdir -p src/rob_box_voice src/rob_box_mcp_tools src/rob_box_perception_msgs src/rob_box_supervisor_msgs src/rob_box_dialog_msgs

# ============================================================
# ОПТИМИЗАЦИЯ СЛОЕВ ДЛЯ КЕШИРОВАНИЯ (dependencies → config → code)
# ============================================================

# Шаг 1: Копируем package.xml для rosdep (зависимости меняются редко)
COPY src/rob_box_voice/package.xml /ws/src/rob_box_voice/
COPY src/rob_box_mcp_tools/package.xml /ws/src/rob_box_mcp_tools/

# Шаг 2: установка ROS зависимостей через rosdep — УДАЛЁН (issue #2378, devops).
#
# До этого PR здесь стояло:
#     . /opt/ros/${ROS_DISTRO}/setup.sh && \
#     . /ws/install/setup.sh && \
#     rosdep update && \
#     rosdep install --from-paths src/rob_box_core ... src/rob_box_supervisor_msgs \
#                    --ignore-src -r -y || true
#
# Это был ЕДИНСТВЕННЫЙ `rosdep install` в проекте после PR #2286 (9414bb3,
# issue #2279) — supervisor/quest перевели на «получай apt-зависимости из базы».
# И он заканчивался на `|| true`: любая ошибка (сеть, отсутствующий ключ,
# битый index) silently проглатывалась, build продолжался. В тёмной ситуации
# (нет сети на runner, rosdep exit 1) это давало «image собрался, но
# apt-зависимости не разрешены» → colcon build падает на `find_package`, или
# ещё хуже — образ стартует без нужных rosidl-зависимостей и первый
# `rclpy import` падает в `Restarting loop` (та же регрессия, что #2081 / #2089).
# Плюс `rosdep update` — это сетевая зависимость каждый cold build, и единственная
# в vision Dockerfiles после закрытия этой регрессии (в quest/Dockerfile
# используется `apt-get install` через локальный apt-cacher-ng, без rosdep).
#
# Лечение: паттерн «build once, share with all» (как для rob_box_supervisor_msgs
# после PR #2286). Все apt-зависимости voice-assistant (python3-httpx,
# python3-aiohttp) добавлены в docker/sound/voice_base/Dockerfile apt-get
# install — оттуда они доступны потребителю. python3-yaml/pil/numpy/action-msgs/
# tf2-ros/nav2-msgs/rclpy уже стоят в rob_box_base:rtabmap (introlab3it/
# rtabmap_ros:humble-latest). python3-openai НЕ существует в apt — rob_box_llm
# ставит openai через pip в setup.py install_requires; <exec_depend>
# python3-openai</exec_depend> в его package.xml — техдолг (другая зона),
# но раньше rosdep его проглатывал через || true; теперь он просто не вызывается.
#
# Acceptance (issue #2378):
#   - Build voice-assistant с пустым network даст exit code != 0 только если
#     colcon build сам захочет сеть (он не захочет — все deps локальны).
#   - `rosdep install` больше НИГДЕ в vision/ не вызывается (был единственный
#     экземпляр — здесь). supervisor/quest уже без него после PR #2286.
#   - voice-base apt-слой единственный, инвалидируется bump'ой BUILD_VERSION
#     (см. docker/sound/voice_base/Dockerfile) — артефакт переиспользуется.

# =============================================================================
# Шаг 2.5: APP-LAYER PYTHON ЗАВИСИМОСТИ (issue #2277)
# =============================================================================
# ВАЖНО: Этот слой СТАВИТСЯ ДО COPY Python-исходников (Шаг 8). Все pip-пакеты
# ниже не зависят от нашего кода — только от PyPI. Если перенести их ПОСЛЕ
# `COPY src/rob_box_*/rob_box_*`, любая правка .py инвалидирует ~5 минут
# компиляции resemblyzer/llvmlite на arm64 (run #34342854085 показал 8m25s
# вместо ожидаемых ~1m при тёплом кеше).
#
# Раньше было 7 отдельных RUN pip3 install ... ПОСЛЕ Step 8 + 2 ДУБЛЯ
# (resemblyzer x2, coverage+pyyaml x2). Дубли — артефакт параллельных
# hotfix-коммитов (#1101, #1104, #1160), которые никто не чистил.
# Все пакеты объединены в ОДИН RUN: один слой, одна транзакция pip,
# один cache-key, никаких дублей.
#
# Почему НЕ voice_base: ~10 GB pytorch/vosk/yandex/renardo cache
# инвалидируется для всех потребителей (voice_assistant, supervisor,
# quest). aiohttp/prometheus/resemblyzer/coverage/pyyaml/ddgs/
# duckduckgo-search — лёгкие, ставятся в app-layer точечно.
#
# Пакеты:
#   - aiohttp — rob_box_quest ws-server
#   - prometheus_client — metrics endpoint audio_node (issue #1160)
#   - resemblyzer — speaker_id_node (issue #1077); на ARM64 компилирует
#     llvmlite ~3 min, на x86 — pre-built wheel
#   - coverage, pyyaml — runtime-pin для resemblyzer → librosa → numba
#     (issue #1101: coverage.types.Tracer, pyyaml C-парсер)
#   - sherpa-onnx — модель голоса CAM++ (core/voice_model.py, #3999, #4156); колесо cp314 есть для arm64 и
#     x86, свой onnxruntime внутри. Веса в образ не кладём: их ставит на хост Ресурсный пак
#   - ddgs — переименованный duckduckgo-search (issue #1104); search_web
#     и music_skill (search_artist_style) пробуют импорт ddgs ПЕРВЫМ
#   - duckduckgo-search — fallback в web_search.py (импорт-цепочка
#     ddgs → duckduckgo_search), нельзя убирать
#   - opentelemetry-sdk, opentelemetry-exporter-otlp, opentelemetry-instrumentation-httpx —
#     трассы stt_node и tts_node (#1234, #5413). Без них rob_box_voice.observability.tracing —
#     no-op: до 11.12.2026 в образ попадал только opentelemetry-api (зависимость mcp), и трасс
#     с робота не было вовсе. Версии закреплены под opentelemetry-api 1.46.1 из voice-base:
#     `pip install --dry-run` в образе dev-d769a04 ставит 12 пакетов и не трогает ни одного
#     стоящего (grpcio и protobuf уже есть). Список сверяет с requirements.txt
#     tests/unit/docker/test_voice_image_otel_packages.py.
#   - нижние версии пакетов этого слоя не ниже, чем в docker/sound/voice_assistant/requirements.txt (его правит
#     dependabot, а сборка не читает): pyyaml 6.0.3 из системного python3-yaml уже выполнял «>=6.0», и бамп
#     #7472 до 6.0.5 в образ не дошёл (#7481). Сверяет tests/unit/docker/test_voice_image_requirements_floors.py.
RUN pip3 install --no-cache-dir --retries 5 --timeout 300 \
    "aiohttp>=3.14.5,<4.0" \
    "prometheus_client>=0.20.0" \
    "resemblyzer" \
    "coverage>=7.18.0" \
    "pyyaml>=6.0.5" \
    "ddgs>=9.16.1" \
    "duckduckgo-search>=8.0.0" \
    "opentelemetry-sdk==1.46.1" \
    "opentelemetry-exporter-otlp==1.46.1" \
    "opentelemetry-instrumentation-httpx==0.67b1" \
    "sherpa-onnx==2.0.4" && \
    python3 -c "import sherpa_onnx; print('sherpa-onnx', sherpa_onnx.__version__)" && \
    python3 -c "import numpy, scipy.signal; print('numpy', numpy.__version__, 'scipy', scipy.__version__)" && \
    python3 -c "from opentelemetry.sdk.trace import TracerProvider; from opentelemetry.exporter.otlp.proto.grpc.trace_exporter import OTLPSpanExporter; from opentelemetry.instrumentation.httpx import HTTPXClientInstrumentor; print('opentelemetry: sdk, otlp grpc exporter, httpx instrumentation — ok')"

# IDL-пакеты — готовые из общего образа msgs (stage `msgs` в шапке), а не
# компиляцией здесь. Стоит ПОСЛЕ pip-слоя: новый MSGS_IMAGE не пересобирает
# resemblyzer/llvmlite.
#   - rob_box_supervisor_msgs: avatar_supervisor (AV-12 / AV-5). Issue #2279:
#     voice-assistant публикует согласованный workspace, supervisor
#     наследует его FROM и сам типы не пересобирает (#2081 / #2089).
#   - rob_box_dialog_msgs: типы диалога v2 (ADR-0150 PR-2, #3687).
#   - rob_box_perception_msgs: события восприятия.
# Копируем ПО ПАКЕТУ, а не /ws/install целиком: в /ws/install уже лежат
# setup-скрипты рабочего пространства voice-base (audio_common_msgs там с #6408
# нет - он из apt, в /opt/ros), их не затираем.
# Скрипты colcon в /ws/install находят пакеты перебором каталогов.
COPY --from=msgs /ws/install/rob_box_supervisor_msgs /ws/install/rob_box_supervisor_msgs
COPY --from=msgs /ws/install/rob_box_dialog_msgs /ws/install/rob_box_dialog_msgs
COPY --from=msgs /ws/install/rob_box_perception_msgs /ws/install/rob_box_perception_msgs

# Шаг 3: Копируем setup.py и CMakeLists.txt (структура пакета меняется редко)
COPY src/rob_box_voice/setup.py /ws/src/rob_box_voice/
COPY src/rob_box_voice/setup.cfg /ws/src/rob_box_voice/
COPY src/rob_box_mcp_tools/setup.py /ws/src/rob_box_mcp_tools/
COPY src/rob_box_mcp_tools/setup.cfg /ws/src/rob_box_mcp_tools/

# Шаг 4: Копируем конфигурационные файлы и ресурсы
COPY src/rob_box_voice/resource /ws/src/rob_box_voice/resource
COPY src/rob_box_mcp_tools/resource /ws/src/rob_box_mcp_tools/resource

# Шаг 5: Копируем launch файлы и конфигурации
COPY src/rob_box_voice/launch /ws/src/rob_box_voice/launch
COPY src/rob_box_voice/config /ws/src/rob_box_voice/config


# ============================================================
# ИНВАЛИДАЦИЯ КЕША ДЛЯ PYTHON КОДА
# ============================================================
# BuildKit кеширует COPY layers по content hash файлов.
# Но на self-hosted runners кеш может быть stale.
# SOURCE_HASH передаётся из workflow и инвалидирует кеш при изменении кода.
ARG SOURCE_HASH=unknown
RUN echo "Source hash: ${SOURCE_HASH}" > /tmp/.source_hash

# Шаг 8: Копируем исходный код Python (меняется чаще всего - последний слой!)
COPY src/rob_box_voice/rob_box_voice /ws/src/rob_box_voice/rob_box_voice
COPY src/rob_box_mcp_tools/rob_box_mcp_tools /ws/src/rob_box_mcp_tools/rob_box_mcp_tools
# rob_box_nav_common (#4932): остановка FollowPath и адаптер tf2 тулов навигации - переехали из ядра,
# в пине rob_box_dialog_core их не будет. Пакет маленький - целиком одним слоем.
COPY src/rob_box_nav_common /ws/src/rob_box_nav_common

# После копирования Python исходников можно переиспользовать patch helper для
# ремонта broken Renardo SynthDef-ов в установленном пакете.
COPY docker/sound/voice_assistant/fix_brass_scd.py /tmp/fix_brass_scd.py
RUN python3 /tmp/fix_brass_scd.py && rm /tmp/fix_brass_scd.py

# Live 13.08 — тихие ворнинги renardo при каждом старте контейнера:
#   "Could not read conf.json file..." (Settings/conf.py ищет свой conf.json
#   ВНУТРИ pip-пакета и создаёт его в writable-слое при первом импорте) и
#   ".../FoxDotEditor/themes/default.json color config file not found!"
#   (headless-образ не содержит GUI-редактор FoxDotEditor, renardo падает в
#   fallback-путь). Оба косметические, но замусоривают логи робота.
#   Создаём оба файла заранее — импорт перестаёт ворнить.
#   Пути считаем от места, куда pip поставил renardo_lib (Lyrical, #6302): на Humble это был
#   /usr/local/lib/python3.10/dist-packages, на Lyrical - окружение базы /opt/robbox-venv. find_spec пакет
#   не импортирует, иначе conf.json создал бы сам renardo. Каталог тем renardo ищет рядом с каталогом
#   пакетов: Settings/__init__.py, FOXDOT_EDITOR_ROOT = <пакеты>/../FoxDotEditor/FoxDotEditor.
RUN python3 - <<'PY'
import importlib.util, json, os
package_dir = importlib.util.find_spec("renardo_lib").submodule_search_locations[0]
conf = os.path.join(package_dir, "Settings", "conf.json")
if not os.path.exists(conf):
    json.dump({
        "ADDRESS": "localhost", "PORT": 57110, "PORT2": 57120,
        "FONT": "Consolas", "SUPERCOLLIDER": "", "BOOT_ON_STARTUP": False,
        "CHECK_FOR_UPDATE": True, "SC3_PLUGINS": False, "MAX_CHANNELS": 2,
        "SAMPLES_DIR": "", "SAMPLES_PACK_NUMBER": 0, "GET_SC_INFO": True,
        "USE_ALPHA": True, "ALPHA_VALUE": 0.8, "MENU_ON_STARTUP": True,
        "CONSOLE_ON_STARTUP": True, "LINENUMBERS_ON_STARTUP": True,
        "TREEVIEW_ON_STARTUP": False, "TRANSPARENT_ON_STARTUP": False,
        "RECOVER_WORK": True, "LINE_NUMBER_MARKER_OFFSET": 0,
        "AUTO_COMPLETE_BRACKETS": True, "CPU_USAGE": 2, "CLOCK_LATENCY": 0,
        "FORWARD_ADDRESS": "", "FORWARD_PORT": 0, "COLOR_THEME": "cyborg",
        "TEXT_COLORS": "default",
    }, open(conf, "w"))
themes = os.path.realpath(os.path.join(package_dir, "..", "..", "FoxDotEditor", "FoxDotEditor", "themes"))
os.makedirs(themes, exist_ok=True)
theme = os.path.join(themes, "default.json")
if not os.path.exists(theme):
    # ВАЖНО: conf.py делает json_object[TEXT_COLORS]['plaintext'] и т.д.
    # Т.е. файл ДОЛЖЕН быть вложенным словарём {"default": {...}}.
    # Плоская схема ломает импорт renardo_lib.runtime:
    # KeyError: 'default' (live 13.08, round-2 hotfix).
    json.dump({
        "default": {
            "plaintext": "#ffffff", "background": "#1a1a1a",
            "functions": "#bf4acc", "key_types": "#29abe2",
            "user_defn": "#29abe2", "other_kws": "#49db8b",
            "comments": "#666666", "numbers": "#e89c18",
            "strings": "#eae02a", "dollar": "#ec4e20",
            "arrow": "#eae02a", "players": "#ec4e20",
            "prompt_fg": "#ffffff", "prompt_bg": "#1a1a1a",
            "console_text": "#ffffff", "console_bg": "#1a1a1a",
        },
    }, open(theme, "w"))
print("renardo conf.json + FoxDotEditor theme stub created:", conf, theme)
PY

# (Шаги pip install, ранее жившие здесь, перенесены в Шаг 2.5 выше —
# до COPY Python-исходников, см. issue #2277. Дубли и комментарии к ним
# удалены: aiohttp/prometheus_client/resemblyzer/coverage/pyyaml/ddgs/
# duckduckgo-search теперь ставятся одним RUN.)

# Шаг 9: Копируем scripts
COPY src/rob_box_voice/scripts /ws/src/rob_box_voice/scripts

# Шаг 10: Копируем FoxDot SC init скрипт для sclang
# sclang читает этот файл при старте контейнера, регистрирует OSCdef /foxdot
# на порту 57120 для получения запросов на компиляцию SynthDef-ов от renardo.
COPY docker/sound/voice_assistant/foxdot_init.sc /ws/foxdot_init.sc
COPY docker/sound/voice_assistant/custom_synthdefs /ws/custom_synthdefs

# ============================================================
# Шаг 10.5: ЯДРО ДИАЛОГА ИЗ ПУБЛИЧНОГО ПАКЕТА (ADR-0167 Ш3)
# ============================================================
# Ядро (rob_box_core, rob_box_llm, rob_box_harness, rob_box_dialog,
# rob_box_dialog_host, rob_box_music + частичные rob_box_mcp_tools: owner_event,
# voice_request, base) вынесено в krikz/rob_box_dialog_core и ставится pip'ом
# по тегу, а НЕ colcon'ом из src/ (ADR-0167 §2.2 / §4 Ш3). Модули кладутся в
# site-packages; rob_box_voice и rob_box_mcp_tools импортируют их оттуда.
# Ставится ДО colcon: colcon собирает только ROS-хосты (rob_box_voice) и
# полный ROS-пакет rob_box_mcp_tools, а ядро уже лежит в окружении.
RUN pip3 install --no-cache-dir \
    "rob-box-dialog-core @ git+https://github.com/krikz/rob_box_dialog_core@v0.7.410"

# ============================================
# 🚀 СБОРКА ROS2 ПАКЕТОВ
# ============================================

# ИСПРАВЛЕНИЕ: Убираем проблемные CMAKE_LIBRARY_PATH и CMAKE_FIND_ROOT_PATH,
# которые мешают правильному поиску библиотек через CMake package config.
# Sourcing /opt/ros/lyrical/setup.sh достаточно для правильной настройки путей.
# В production image не используем --symlink-install: для ament_python это ведет
# к setup.py develop --editable, а поведение editable-режима зависит от версии setuptools.
# ДОПОЛНИТЕЛЬНО: очищаем CMake кеш перед сборкой для избежания проблем с base image
# Lyrical (#6302): colcon в PATH - обёртка из окружения базы, она даёт узлам шебанг окружения. Проверяем это
# сразу после сборки: с шебангом /usr/bin/python3 узел не увидел бы torch, vosk и ядро диалога и упал бы уже
# на роботе, на первом импорте.
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && \
    . /ws/install/setup.sh && \
    rm -rf /opt/ros/${ROS_DISTRO}/share/*/cmake/*.cmake~ && \
    ldconfig && \
    colcon build \
    --packages-select rob_box_nav_common rob_box_mcp_tools rob_box_voice \
    --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON && \
    for node in rob_box_voice/dialog_node rob_box_voice/tts_node rob_box_mcp_tools/mcp_server; do \
        head -n 1 "/ws/install/${node%%/*}/lib/${node}" | grep -qxF "#!${VIRTUAL_ENV}/bin/python3" \
            || { echo "узел ${node}: шебанг $(head -n 1 "/ws/install/${node%%/*}/lib/${node}"), нужен окружения ${VIRTUAL_ENV}" >&2; exit 1; }; \
    done

# Сторож старта (Lyrical, #6302): файл запуска голоса читается тем `ros2`, который найдёт стартовый скрипт.
# Файл живёт в docker/sound/config и на роботе приходит томом /config, но импортирует rob_box_core из образа:
# с `ros2` на системном Python контейнер падал на старте при зелёной сборке (обёртка ros2 - в базе, #6392).
# Файл подключается из контекста сборки по тому же пути, что на роботе; `--show-args` только читает описание
# запуска - узлы не стартуют. Тот же приём у perception и lslidar (tests/unit/docker/test_launch_start_guards.py).
RUN --mount=type=bind,source=docker/sound/config/voice_assistant,target=/config/voice_assistant \
    . /opt/ros/${ROS_DISTRO}/setup.sh && \
    . /ws/install/setup.sh && \
    test "$(command -v ros2)" = "${VIRTUAL_ENV}/bin/ros2" && \
    ros2 launch /config/voice_assistant/voice_assistant_headless.launch.py --show-args > /dev/null

# Source workspace
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc && \
    echo "source /ws/install/setup.bash" >> /root/.bashrc

# ROS2 и Zenoh environment variables
ENV ROS_DOMAIN_ID=0
ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp
ENV RUST_LOG=zenoh=info
ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ENV ZENOH_CONFIG=/config/shared/zenoh_session_config.json5

# Аудио environment variables
ENV AUDIODEV=hw:ArrayUAC10,0
ENV ALSA_CARD=ArrayUAC10

# Пути к данным
ENV SOUND_PACK_DIR=/ws/sound_pack
# Поставка Химеры едет в образе (ADR-0175 шаг 1.1, #5152). Монтирование чекаута
# ../../sound_pack:/ws/sound_pack:ro перекрывает тот же путь; без тома остаётся копия образа.
# CHIMERA_PACKAGE_DIR не задаём: дефолт package_dir() — /ws/sound_pack/chimera.
COPY sound_pack/chimera /ws/sound_pack/chimera

# Движок CHIMERA (#5492): бинарь, SOURCE_SHA, словари и лицензии из стадии chimera.
# Проба идёт уже на платформе образа: бинарь запускается, находит словарь по зашитому пути и знает ключ
# быстрого рендера — незнакомый ключ он пропускает молча и поёт вчетверо дольше.
COPY --from=chimera /out /opt/chimera
RUN /opt/chimera/chimera syllables "привет" > /dev/null \
    && case "$(/opt/chimera/chimera help)" in *--fast*) ;; *) echo "CHIMERA: нет --fast" >&2; exit 1 ;; esac \
    && case "$(/opt/chimera/chimera help)" in *creature-score*) ;; *) echo "CHIMERA: звери не поют" >&2; exit 1 ;; esac \
    && test "$(/opt/chimera/chimera render speech - "a" male --fast | wc -c)" -gt 48000 \
    && test -s /opt/chimera/SOURCE_SHA

# Тренер (#7602): постоял, присел, встал - и программа называет одно приседание.
COPY --from=sensorio /out/watch /opt/sensorio/watch
RUN printf '%s\n' '0,,,0,,0' '1,,,0,,0' '2,,,-90,,30' '3,,,0,,0' | /opt/sensorio/watch | grep -q '"count":1,"say":"Раз"'

ENV TTS_CACHE_DIR=/config/voice_assistant/tts_cache

# Проверки здоровья в образе нет: она записана в compose службы — один источник (#5516).
# Прежняя строка HEALTHCHECK звала команду ros2: проба запускала бы демон ros2cli в контейнере.
# Compose её перекрывал, и строка годами расходилась с тем, что проверяется на самом деле.
# Образ supervisor собирается FROM этого образа: проверку узла audio_node он наследовать не должен.

# Точка входа
ENTRYPOINT ["/bin/bash", "-c", "source /ws/install/setup.bash && exec \"$@\"", "--"]

# По умолчанию запускаем через startup script
CMD ["/scripts/start_voice_assistant.sh"]
