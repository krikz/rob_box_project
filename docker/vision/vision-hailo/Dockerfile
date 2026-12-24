# ADR-0089 Phase 1: AI HAT+ 26 TOPS inference service (Vision Pi).
#
# Base: ros2-zenoh (та же база, что oak-d / led-matrix).
# Workspace: rob_box_perception_msgs + rob_box_perception собираются
# здесь через colcon в /ws/install (паттерн docker/main/perception).
# Скрипты запуска НЕ копируются в образ — монтируются volume'ами:
#   ./scripts/vision-hailo:/scripts:ro   (start_vision_hailo.sh)
#   ./scripts:/ros_scripts:ro            (ros_with_namespace.sh)
#
# Phase 1 (default): HAILO_ENABLED=false → stub-режим, железо/HailoRT
# не нужны. Реальный inference (hailo_enabled=true) — Phase 1.5,
# отдельной задачей после установки HEF на Vision Pi.
#
# Phase 1 acceptance (см. ADR-0089 §9):
#   hailortcli scan на Vision Pi возвращает `hailo8` device.
#
# Phase 1 binding strategy — см. ADR-0099:
#   - hailo_platform (Python binding) **опциональный** на Phase 1 —
#     capability-honest (ADR-0018) stub-режим. Real install — Phase 1.5
#     (отдельная карточка, .deb/.whl от Hailo Developer Zone).
#   - HAILO_INSTALL_C_DEV=true (default) — ставит libhailort-dev через apt
#     как C-заголовки для Phase 1.5/2 build-wheel. На CI без Hailo apt-repo
#     ставится best-effort || true.
#   - HAILO_INSTALL_C_DEV=false — пропускаем apt-шаг полностью (для offline build).
#
# ============================================================
# Сборочный шов (docs/plans/2026-09-15-builder-runtime-seam.md, этап 4)
# ============================================================
# Интерфейс шва здесь ШИРЕ, чем /ws/install (план §2.3):
#   1. /ws/install            — продукт colcon build, идёт через COPY --from=builder.
#   2. hailort .whl           — ГОТОВОЕ колесо под Python образа (cp314 на Lyrical),
#                               компиляции не требует, поэтому ставится ПРЯМО в
#                               рантайм-стадии, минуя builder (план §2.3 п.3). ABI
#                               совпадает: обе стадии — один и тот же BASE_IMAGE,
#                               один Python.
#   3. libhailort.so.4.24.0   — внешний бинарный артефакт (не продукт сборки),
#                               ставится в рантайм-стадии рядом с wheel'ом: без
#                               него `import hailo_platform` падает при старте.
#   4. hailort-pcie-driver    — kernel-модуль, живёт на ХОСТЕ (Vision Pi), в образ
#                               не попадает вообще (ADR-0089 §4, /dev/hailo0
#                               пробрасывается как device). Вне зоны шва.
# Из рантайма шов убирает: rosidl-default-generators, ament-cmake,
# ament-cmake-python, libhailort-dev (C-заголовки), /ws/src, /ws/build, /ws/log
# и промежуточные артефакты pip.
#
# ЧЕСТНАЯ ОГОВОРКА (план §2.1): BASE_IMAGE наследует build-essential/cmake/
# colcon/rosdep/git от ros:humble-ros-base (апстрим OSRF), и обе стадии стоят
# на нём же — этот унаследованный тулчейн в рантайме ОСТАЁТСЯ. Шов убирает
# только то, что добавляет поверх базы сам этот файл. Говорить "рантайм без
# компилятора" было бы неправдой (ADR-0018).
#
# Про pip и --prefix: раскладка зависит от версии pip. Debian-патч sysconfig
# (python3-pip 22.0.2) кладёт файлы в /pyinstall/local/lib/pythonX.Y/dist-packages,
# новый pip (после `pip install --upgrade pip` или пересборки базы) — в
# /pyinstall/lib/pythonX.Y/site-packages. Рантайм-интерпретатор Debian видит только
# /usr/local/lib/pythonX.Y/dist-packages. Поэтому builder после pip install
# нормализует всё в /pyinstall/lib/pythonX.Y/dist-packages (local/ вливается,
# site-packages переименовывается), проверяет import, а в рантайм идёт
# `COPY --from=builder /pyinstall /usr/local` — независимо от поведения pip.

ARG ROS_DISTRO=lyrical
ARG BASE_IMAGE=ghcr.io/krikz/rob_box_base:ros2-zenoh-${ROS_DISTRO}

# Общий образ ROS-сообщений (docker/msgs/Dockerfile): src/rob_box_*_msgs
# компилируются ОДИН раз за прогон, а не в каждом образе (rosidl под qemu —
# 4-14 минут на пакет). Тег по хэшу пакетов вычисляет gen_build_matrix.py и
# передаёт build-arg'ом; без него сборка падает сразу на имени образа.
ARG MSGS_IMAGE=MSGS_IMAGE-build-arg-is-required
FROM ${MSGS_IMAGE} AS msgs

# ============================================================
# Stage 1: builder — тулчейн rosidl-кодогенерации + colcon build
# ============================================================
FROM ${BASE_IMAGE} AS builder

ARG ROS_DISTRO=lyrical
ARG APT_PROXY=""

ENV ROS_DISTRO=${ROS_DISTRO} \
    DEBIAN_FRONTEND=noninteractive

# apt-cacher-ng на build-хосте. Раннер уже передаёт APT_PROXY этому сервису
# (build-args в "L-Build Pi Services.yml" / "L-Build Single Service.yml"),
# но Dockerfile его не объявлял — build-arg молча игнорировался, и apt ходил
# напрямую в packages.ros.org. Та же дыра, что нашёл пилот led_matrix
# (коммит dc7ed68a2): ARG APT_PROXY обязан быть в ОБЕИХ стадиях, иначе
# multi-stage гоняет apt-get update дважды мимо кеша и удваивает шанс поймать
# "Hash Sum mismatch" на рассинхронизированном edge CDN.
# Паттерн 1:1 из docker/base/Dockerfile.ros2-zenoh.
RUN if [ -n "$APT_PROXY" ]; then \
        PROXY_HOST=$(echo "$APT_PROXY" | sed 's|.*://\([^:/]*\).*|\1|'); \
        PROXY_PORT=$(echo "$APT_PROXY" | sed 's|.*://[^:]*:\([0-9]*\).*|\1|'); \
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
            echo "OK: APT proxy $APT_PROXY"; \
        else \
            echo "WARN: APT proxy недоступен, идём напрямую"; \
        fi \
    fi

# Build-time тулчейн для rosidl msg-пакета rob_box_perception_msgs.
# rosidl-default-generators / ament-cmake / ament-cmake-python — build-only,
# в рантайм не попадут. nav-msgs/control-msgs нужны и на генерации, и в
# рантайме (в рантайм-стадии ставятся отдельно).
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get dist-upgrade -y && apt-get install -y --no-install-recommends \
        python3-pip \
        ros-${ROS_DISTRO}-rosidl-default-generators \
        ros-${ROS_DISTRO}-rosidl-default-runtime \
        ros-${ROS_DISTRO}-ament-cmake \
        ros-${ROS_DISTRO}-ament-cmake-python \
        ros-${ROS_DISTRO}-nav-msgs \
        ros-${ROS_DISTRO}-control-msgs \
    && rm -rf /var/lib/apt/lists/*

# HailoRT C-binding (libhailort-dev) — C-ЗАГОЛОВКИ для сборки Python wheel из
# исходников (ADR-0099 §2.1 п.2). Это build-time артефакт, поэтому после
# введения шва он живёт в builder-стадии и в рантайм не переезжает.
# Optional на CI без Hailo apt-repo (best-effort, capability-honest stub).
# Реальная рантайм-библиотека — libhailort.so.4.24.0 из вендорского пака,
# она ставится в рантайм-стадии ниже, и её отсутствие здесь ничего не ломает.
ARG HAILO_INSTALL_C_DEV=true
RUN if [ "${HAILO_INSTALL_C_DEV}" = "true" ]; then \
        apt-get update && \
        apt-get install -y --no-install-recommends libhailort-dev || \
            echo "WARN: libhailort-dev install skipped (Hailo apt-repo недоступен на CI — capability-honest, Phase 1 stub OK)"; \
        rm -rf /var/lib/apt/lists/*; \
    else \
        echo "HAILO_INSTALL_C_DEV=false — пропускаем apt-шаг (offline build)"; \
    fi

# Smoke-test устройства — в scripts/vision-hailo/hailo_device_smoke.sh (зовётся
# из start_vision_hailo.sh только при HAILO_ENABLED=true). hailortcli в этот
# образ НЕ ставится (он в hailort_*.deb, а здесь только wheel + .so), поэтому
# smoke сканирует через hailo_platform.Device.scan() (#3090).

# ---------- workspace (паттерн docker/main/perception) ----------
WORKDIR /ws
RUN mkdir -p src

# 1. package.xml (метаданные) — кэшируются отдельно
COPY src/rob_box_perception_msgs/package.xml /ws/src/rob_box_perception_msgs/
# ADR-0150 PR-2 (#3687): rob_box_perception зависит от rob_box_dialog_msgs
# (vision_face_node читает SpeakerResult для слияния голос -> лицо).
COPY src/rob_box_dialog_msgs/package.xml /ws/src/rob_box_dialog_msgs/
# rob_box_perception объявляет exec_depend на rob_box_core (#4001/#4002): ядро здесь не собирается colcon'ом,
# а ставится pip'ом по пину в конце builder-стадии (#4932 шаг 2, шаг 7 ниже). Ключа rob_box_core в
# рабочем пространстве нет — rosdep его пропускает (-r), colcon считает зависимость внешней.
# ADR-0169 (#4369): описания Предметов карты (item_portrait) берут из rob_box_nav_common темы слоя и слова классов.
COPY src/rob_box_nav_common/package.xml /ws/src/rob_box_nav_common/
COPY src/rob_box_perception/package.xml /ws/src/rob_box_perception/

# 2. rosdep (best-effort — apt-зависимости явно установлены выше)
# apt-get update ОБЯЗАТЕЛЕН перед rosdep: apt-блок выше заканчивается
# `rm -rf /var/lib/apt/lists/*`, а rosdep install внутри вызывает
# `apt-get install` — без списков он падает с «Unable to locate package»
# (реально поймано на katana, run 35617451547, build-ros2-control:
# E: Unable to locate package ros-lyrical-xacro). До шва этого не было
# видно: xacro ставился явным apt-блоком, и rosdep'у нечего было
# доустанавливать. Там, где rosdep стоит с `|| true`, эта же дыра молча
# превращала его в no-op.
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && \
    apt-get update && \
    rosdep update || true; \
    rosdep install --from-paths src --ignore-src -r -y || true

# 3. setup.py / setup.cfg / requirements — реже, чем код.
# --prefix=/pyinstall: в рантайм уезжает только готовый результат (.py/.so),
# без pip-кеша и промежуточных артефактов. Нормализация раскладки (см. шапку)
# + import-сторож: pytz не должен пропасть уже на роботе, а не в CI.
COPY src/rob_box_perception/setup.py /ws/src/rob_box_perception/
COPY src/rob_box_perception/setup.cfg /ws/src/rob_box_perception/
COPY src/rob_box_perception/requirements.txt /tmp/perception_requirements.txt
RUN pip3 install --break-system-packages --retries 5 --timeout 120 --no-cache-dir --prefix=/pyinstall -r /tmp/perception_requirements.txt && \
    rm /tmp/perception_requirements.txt && \
    if [ -d /pyinstall/local ]; then \
        cp -a /pyinstall/local/. /pyinstall/ && rm -r /pyinstall/local; \
    fi && \
    for d in /pyinstall/lib/python3*; do \
        if [ -d "$d/site-packages" ]; then \
            mkdir -p "$d/dist-packages" && \
            cp -a "$d/site-packages/." "$d/dist-packages/" && \
            rm -r "$d/site-packages"; \
        fi; \
    done && \
    if [ -z "$(find /pyinstall/lib -maxdepth 2 -type d -name dist-packages 2>/dev/null)" ]; then \
        echo "FATAL: после нормализации нет /pyinstall/lib/pythonX.Y/dist-packages"; \
        find /pyinstall -maxdepth 4 -type d; \
        exit 1; \
    fi && \
    PYTHONPATH="$(echo /pyinstall/lib/python3*/dist-packages)" python3 -c "import pytz"

# IDL-пакеты rob_box_perception_msgs и rob_box_dialog_msgs — готовые из общего
# образа msgs (stage `msgs` в шапке), а не компиляцией здесь. Их package.xml
# уже в src (для rosdep выше): colcon видит зависимость, но не собирает её
# (нет в --packages-select) и берёт из /ws/install.
COPY --from=msgs /ws/install /ws/install

# 4. data_files (resource / prompts / launch из setup.py) — изменяются иногда
COPY src/rob_box_perception/resource /ws/src/rob_box_perception/resource
COPY src/rob_box_perception/prompts /ws/src/rob_box_perception/prompts
COPY src/rob_box_perception/launch /ws/src/rob_box_perception/launch

# 5. весь исходный код (горячий слой). SOURCE_HASH инвалидирует кэш
# при изменении src/rob_box_perception* и src/rob_box_nav_common (issue #2314 pattern).
ARG SOURCE_HASH=unknown
RUN echo "Source hash: ${SOURCE_HASH}" > /tmp/.source_hash
COPY src/rob_box_nav_common /ws/src/rob_box_nav_common
COPY src/rob_box_perception /ws/src/rob_box_perception

# 6. сборка ноды (msgs уже собраны слоем выше)
#
# --symlink-install УБРАН (урок пилота led_matrix, коммит 037d982bf, уточнение
# к плану §2.2): с этим флагом colcon кладёт в /ws/install не копии, а
# symlink'и/egg-link обратно в /ws/build и /ws/src. Интерфейс шва — только
# /ws/install, поэтому в рантайме такой install оказался бы битым
# (ModuleNotFoundError rob_box_perception, отсутствующие launch/prompts).
# В одностадийном образе это не проявлялось: /ws/src и /ws/build лежали рядом.
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && \
    colcon build \
    --packages-select rob_box_nav_common rob_box_perception \
    --cmake-args -DCMAKE_BUILD_TYPE=Release

# 7. Ядро диалога из публичного пакета по пину (#4932 шаг 2, ADR-0167 Ш3) — тот же тег, что у voice-assistant и
# telegram-bot (равенство пинов во всех Dockerfile сверяет CI). Восприятие берёт из ядра rob_box_core: persona
# (лица: кличка, галерея), object_classes, battery, message_gate, tf_lookup — до #4932 копия src/ монорепо,
# собранная colcon'ом здесь же. --no-deps: этим модулям хватает stdlib (pytz уже стоит из requirements
# восприятия; PyYAML пакета не тянем — в образе apt python3-yaml); импорт ниже роняет сборку, если новому тегу
# понадобится зависимость. pip обновляется: apt pip 22.0.2 не читает PEP 621-метаданные ядра (#4940) — только в
# builder-стадии, в рантайм едет лишь /pyinstall. Отдельный слой в конце стадии: подъём пина не пересобирает
# colcon. Раскладка /pyinstall нормализуется так же, как в шаге 3.
# --break-system-packages: на Lyrical (Ubuntu 26.04, Python 3.14) системный pip помечен EXTERNALLY-MANAGED
# (PEP 668), и обновление pip без флага падает «externally-managed-environment» (#6302). Тот же флаг, что у
# led_matrix. Установка ядра ниже идёт с --prefix — там проверка PEP 668 не действует.
RUN pip3 install --break-system-packages --no-cache-dir --upgrade pip && \
    pip3 install --no-cache-dir --no-deps --prefix=/pyinstall \
        "rob-box-dialog-core @ git+https://github.com/krikz/rob_box_dialog_core@v0.7.246" && \
    if [ -d /pyinstall/local ]; then \
        cp -a /pyinstall/local/. /pyinstall/ && rm -r /pyinstall/local; \
    fi && \
    for d in /pyinstall/lib/python3*; do \
        if [ -d "$d/site-packages" ]; then \
            mkdir -p "$d/dist-packages" && \
            cp -a "$d/site-packages/." "$d/dist-packages/" && \
            rm -r "$d/site-packages"; \
        fi; \
    done && \
    cd / && PYTHONPATH="$(echo /pyinstall/lib/python3*/dist-packages)" python3 -c \
        "import rob_box_core, rob_box_core.persona, rob_box_core.object_classes, rob_box_core.battery, rob_box_core.message_gate, rob_box_core.tf_lookup; assert rob_box_core.__file__.startswith('/pyinstall/'), rob_box_core.__file__"

# ============================================================
# Stage 2: runtime — та же база, БЕЗ rosidl-генераторов, ament-cmake
#                    и libhailort-dev
# ============================================================
FROM ${BASE_IMAGE}

ARG ROS_DISTRO=lyrical
ARG APT_PROXY=""

LABEL org.opencontainers.image.title="rob_box vision-hailo" \
      org.opencontainers.image.description="AI HAT+ 26 TOPS inference (ADR-0089)" \
      org.opencontainers.image.source="https://github.com/krikz/rob_box_project"

ENV ROS_DISTRO=${ROS_DISTRO} \
    DEBIAN_FRONTEND=noninteractive

# См. комментарий про APT_PROXY в builder-стадии — обязан быть в обеих.
RUN if [ -n "$APT_PROXY" ]; then \
        PROXY_HOST=$(echo "$APT_PROXY" | sed 's|.*://\([^:/]*\).*|\1|'); \
        PROXY_PORT=$(echo "$APT_PROXY" | sed 's|.*://[^:]*:\([0-9]*\).*|\1|'); \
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
            echo "OK: APT proxy $APT_PROXY"; \
        else \
            echo "WARN: APT proxy недоступен, идём напрямую"; \
        fi \
    fi

# Runtime-зависимости. rosidl-default-runtime ОБЯЗАТЕЛЕН: сгенерированный код
# rob_box_perception_msgs подключает typesupport-библиотеки из /opt/ros, без
# него `import rob_box_perception_msgs.msg` падает при старте ноды, а не при
# сборке (план §2.2). nav-msgs/control-msgs не входят в ros-base.
# numpy/opencv/yaml — рантайм-зависимости vision_hailo/vision_face нод.
# netifaces/netaddr — зависимости колеса hailort (hailo_platform импортирует их при import): на Lyrical
# (Python 3.14) колёс netifaces нет — ставим из apt Resolute, а колесо hailort — с --no-deps (#6302).
# rosidl-default-generators / ament-cmake / ament-cmake-python СОЗНАТЕЛЬНО
# отсутствуют — это build-only инструменты, они остались в builder-стадии.
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get dist-upgrade -y && apt-get install -y --no-install-recommends \
        python3-pip \
        python3-numpy \
        python3-opencv \
        python3-yaml \
        python3-netifaces \
        python3-netaddr \
        ros-${ROS_DISTRO}-rosidl-default-runtime \
        ros-${ROS_DISTRO}-nav-msgs \
        ros-${ROS_DISTRO}-control-msgs \
    && rm -rf /var/lib/apt/lists/*

# pip site-packages из builder-стадии (pytz и ядро диалога по пину).
# ABI совпадает — обе стадии на одном BASE_IMAGE, один Python 3.10/glibc.
# Копируем нормализованный /pyinstall — см. шапку файла.
COPY --from=builder /pyinstall /usr/local

# colcon workspace — продукт сборки, единственное, что обязано пересечь шов
# из builder'а. Python-часть сообщений лежит здесь же
# (/ws/install/rob_box_perception_msgs/lib/pythonX.Y/site-packages/...),
# rosidl не ставит её в системные пути.
COPY --from=builder /ws/install /ws/install

# HailoRT Python binding (hailo_platform) — Phase 1.5 real inference (ADR-0099 §2.2).
# Wheel + libhailort.so.4.24.0 — артефакты Hailo Developer Zone (аккаунт), НЕ в git.
# Wheel бандлит python-обвязку, но НЕ libhailort.so — её извлекаем из
# hailort_4.24.0_arm64.deb. Workflow кладёт ОБА файла в build-context из
# /opt/rob_box/vendor/ на build-машине (см. L-Build Pi Services.yml)
# и жёстко падает, если пака нет — сознательно, см. коммит 23dd5b5fb.
# Без wheel'а (HAILO_INSTALL_BINDING != whl) нода capability-honest деградирует
# в stub — HAILO_ENABLED=true без биндинга НЕ даёт real inference.
#
# Колесо под Python образа: на Lyrical — cp314. Hailo его не выпускает, оно собрано кросс-компиляцией из
# исходников hailo-ai/hailort v4.24.0 (scripts/build/hailort_wheel_cross.sh, docs/deployment/hailo-vendor-artifacts.md
# §8) против того же libhailort.so.4.24.0 и лежит в вендор-паке рядом с cp310 (#6302). Имя выбирается по
# интерпретатору: колесо чужой версии Python pip отвергнет невнятной ошибкой платформы, а здесь сборка падает
# с понятной причиной и списком того, что лежит в /wheels.
#
# ПОЧЕМУ В РАНТАЙМ-СТАДИИ, А НЕ В BUILDER (план §2.3 п.2-3): wheel готовый
# (prebuilt), компилятор ему не нужен; .so — внешний бинарь, не продукт
# сборки. Гнать их через шов значило бы копировать в builder то, что builder'у
# не нужно (`import hailo_platform` в rob_box_perception ленивый —
# hailo_device.py:105, vision_hailo_loader.py:322 — colcon build его не
# трогает), и раскладывать установленные файлы по рантайму вручную.
COPY docker/vision/vision-hailo/wheels/ /wheels/
ARG HAILO_INSTALL_BINDING=none
RUN if [ "${HAILO_INSTALL_BINDING}" = "whl" ]; then \
        PYTAG="$(python3 -c 'import sys; print("cp%d%d" % sys.version_info[:2])')" && \
        WHEEL="/wheels/hailort-4.24.0-${PYTAG}-${PYTAG}-linux_aarch64.whl" && \
        { [ -f "${WHEEL}" ] || { echo "FATAL: нет ${WHEEL} (Python образа ${PYTAG}); в /wheels:"; ls -la /wheels; exit 1; }; } && \
        pip3 install --break-system-packages --no-cache-dir --no-deps "${WHEEL}" && \
        install -m 0755 /wheels/libhailort.so.4.24.0 /usr/lib/ && \
        ln -sf libhailort.so.4.24.0 /usr/lib/libhailort.so && \
        ldconfig && \
        python3 -c "import hailo_platform; print('hailo_platform', hailo_platform.__version__)"; \
    else \
        echo "HAILO_INSTALL_BINDING=${HAILO_INSTALL_BINDING}: hailo_platform НЕ установлен (capability-honest stub, ADR-0099 §2.2)"; \
    fi && \
    rm -rf /wheels

# Сторож старта (#6302): обе службы на этом образе стартуют `exec ros2 launch` — vision-hailo
# (start_vision_hailo.sh → rob_box_perception vision_hailo.launch.py) и vision-face в compose
# (start_vision_face.sh → rob_box_perception vision_face.launch.py). Файлы запуска и общая фабрика launch_factory
# читаются тем `ros2`, которым пойдёт старт, со всеми импортами: иначе образ собирается зелёным, а контейнер падает
# на старте. --show-args узлы не запускает, поэтому узел детектора ещё и импортируется: ему нужны и ядро из pip, и
# rob_box_nav_common из /ws (#4369).
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && . /ws/install/setup.sh && \
    ros2 launch rob_box_perception vision_hailo.launch.py --show-args > /dev/null && \
    ros2 launch rob_box_perception vision_face.launch.py --show-args > /dev/null && \
    python3 -c "import rob_box_perception.vision_hailo_node"

WORKDIR /ws

# Source workspace
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc && \
    echo "source /ws/install/setup.bash" >> /root/.bashrc

# entrypoint — ros_with_namespace.sh (volume) + start script (volume).
CMD ["/ros_scripts/ros_with_namespace.sh", "/scripts/start_vision_hailo.sh"]
