# Base Dockerfile для Voice Assistant dependencies
# Содержит все Python библиотеки и системные зависимости
# Используется как база для rob_box_voice
#
# Цель: кеширование тяжелых зависимостей (PyTorch, Whisper, etc)
# для быстрой пересборки при изменениях в rob_box_voice коде

ARG BASE_IMAGE=ghcr.io/krikz/rob_box_base:rtabmap
# Issue #2378 (devops, arch review): добавили apt-зависимости voice-assistant
# (python3-httpx, python3-aiohttp) сюда, чтобы voice-assistant/Dockerfile мог
# УБРАТЬ `rosdep update && rosdep install || true` (Шаг 2) — это был
# единственный `rosdep install` в проекте после PR #2286 (9414bb3, issue #2279),
# и он проглатывал сетевые ошибки (`|| true`). Паттерн «build once, share with all»
# (как для rob_box_supervisor_msgs) — apt-зависимости резолвятся здесь,
# consumers (voice-assistant) переиспользуют. Bump при изменении apt-слоя —
# voice-assistant наследует через BASE_IMAGE=$LOCAL_PREFIX:voice-base-$ROS-$TAG
# (см. .github/workflows/L-Build Pi Services.yml build-voice-assistant).
ARG BUILD_VERSION=2026-12-20-6408-audio-common-msgs-apt

FROM ${BASE_IMAGE}

ARG ROS_DISTRO=lyrical

# Метаданные
LABEL org.opencontainers.image.title="Voice Base Image"
LABEL org.opencontainers.image.description="Base image with Python audio/ML dependencies for Voice Assistant"
LABEL org.opencontainers.image.source="https://github.com/krikz/rob_box_project"

# APT через apt-cacher-ng на katana (APT_PROXY передаёт gen_build_matrix.py).
# Базовый образ удаляет свой 02proxy, поэтому без этого блока apt ходил
# напрямую, а прямой путь с katana ненадёжен: GPG error (run 34387765562),
# Hash Sum mismatch у .deb того же размера (run 36421581380, nav2/voice-base).
# Шаблон и причина Pipeline-Depth 0 — docker/base/Dockerfile.ros2-zenoh.
ARG APT_PROXY=""
RUN if [ -n "$APT_PROXY" ]; then \
        PROXY_HOST=$(echo "$APT_PROXY" | sed 's|.*://\([^:/]*\).*|\1|'); \
        PROXY_PORT=$(echo "$APT_PROXY" | sed 's|.*://[^:]*:\([0-9]*\).*|\1|'); \
        if timeout 5 bash -c "cat < /dev/null > /dev/tcp/$PROXY_HOST/$PROXY_PORT" 2>/dev/null; then \
            printf '%s\n' "Acquire::http::Proxy \"$APT_PROXY\";" 'Acquire::http::Timeout "10";' \
                'Acquire::Retries "3";' 'Acquire::http::Pipeline-Depth "0";' > /etc/apt/apt.conf.d/02proxy; \
            echo "✅ Using APT proxy: $APT_PROXY"; \
        else \
            echo "⚠️  APT proxy not accessible, will use direct connection"; \
        fi \
    fi

# ============================================================================
# Системные зависимости (аудио, USB, ROS2)
# ============================================================================
# ВАЖНО: DEBIAN_FRONTEND=noninteractive обязателен — jackd2 (зависимость
# supercollider-language) в postinst задаёт вопросы через debconf и может
# подвесить сборку без TTY.
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get dist-upgrade -y && apt-get install -y debconf-utils \
    && echo "jackd2 jackd/tweak_rt_limits boolean false" | debconf-set-selections \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y \
    python3-pip \
    python3-dev \
    libasound2-dev \
    portaudio19-dev \
    libportaudio2 \
    libportaudiocpp0 \
    ffmpeg \
    alsa-utils \
    pulseaudio \
    libusb-1.0-0 \
    libusb-1.0-0-dev \
    udev \
    git \
    wget \
    curl \
    unzip \
    usbutils \
    supercollider-language \
    sc3-plugins-language \
    ros-dev-tools \
    ros-${ROS_DISTRO}-std-msgs \
    ros-${ROS_DISTRO}-std-srvs \
    ros-${ROS_DISTRO}-sensor-msgs \
    ros-${ROS_DISTRO}-geometry-msgs \
    ros-${ROS_DISTRO}-nav-msgs \
    ros-${ROS_DISTRO}-nav2-msgs \
    ros-${ROS_DISTRO}-control-msgs \
    ros-${ROS_DISTRO}-rtabmap-msgs \
    # #6408: audio_common_msgs из apt, как у quest и CI-образа (раньше - git clone ветки ros2 без закрепа).
    ros-${ROS_DISTRO}-audio-common-msgs \
    ros-${ROS_DISTRO}-ament-cmake \
    ros-${ROS_DISTRO}-rosidl-default-generators \
    ros-${ROS_DISTRO}-rosidl-default-runtime \
    # Issue #2378: добавили python3-httpx + python3-aiohttp для voice-assistant,
    # чтобы он мог убрать `rosdep install || true` (см. Шаг 2 в
    # docker/sound/voice_assistant/Dockerfile). python3-yaml/pil/numpy уже
    # доступны из rob_box_base:rtabmap (introlab3it/rtabmap_ros:lyrical-latest
    # наследует Ubuntu jammy со всем python3-набором). python3-openai
    # НЕ существует в apt — rob_box_llm ставит openai через pip в setup.py
    # install_requires; <exec_depend>python3-openai</exec_depend> в его
    # package.xml — техдолг (не наша зона), но rosdep раньше его проглатывал
    # через || true; после удаления rosdep install — он просто не вызывается.
    python3-httpx \
    python3-aiohttp \
    # Lyrical (#6302): numpy и scipy - из apt, а не из pip. У пинов Humble (numpy 2.2.6, scipy 1.15.3) колёс cp314
    # нет, а в Ubuntu 26.04 пара уже согласована: python3-numpy 2.3.5 + python3-scipy 1.16.3, и против этого
    # numpy собраны пакеты ROS. Сторож пары - после установки requirements.txt ниже.
    python3-numpy \
    python3-scipy \
    && apt-get install -y --reinstall \
    ros-${ROS_DISTRO}-builtin-interfaces \
    ros-${ROS_DISTRO}-rcutils \
    ros-${ROS_DISTRO}-rosidl-runtime-c \
    ros-${ROS_DISTRO}-rosidl-runtime-cpp \
    ros-${ROS_DISTRO}-rosidl-typesupport-c \
    ros-${ROS_DISTRO}-rosidl-typesupport-cpp \
    ros-${ROS_DISTRO}-rosidl-typesupport-fastrtps-c \
    ros-${ROS_DISTRO}-rosidl-typesupport-fastrtps-cpp \
    && rm -rf /var/lib/apt/lists/*
RUN rm -f /etc/apt/apt.conf.d/02proxy

# ============================================================================
# PortAudio без PulseAudio (Lyrical, #6302)
# ============================================================================
# libportaudio2 в Ubuntu 26.04 (19.7.0+git20260206) собран с PulseAudio. Сервера PulseAudio в контейнере голоса
# нет - звук идёт через ALSA/dmix, - и Pa_Initialize() падает целиком: `-9999 Unanticipated host error`,
# `PulseAudio_Initialize: Can't connect to server`. Вместе с ним падают `import sounddevice` (sound_node,
# tts_node, проигрыватель) и pyaudio.PyAudio() (audio_node, микрофон): ни звука, ни слуха. В Ubuntu 22.04
# (PortAudio 19.6) интерфейса PulseAudio не было вовсе.
# Собираем ту же ревизию, что упакована в Ubuntu, но без PulseAudio, в /usr/local: ldconfig отдаёт /usr/local/lib
# раньше системного каталога, поэтому sounddevice и pyaudio берут её. Звуковой путь остаётся как на Humble:
# ALSA, JACK, OSS; демонов в контейнере не прибавляется. Пакеты apt portaudio19-dev и libportaudio2 выше
# остаются ради заголовков ALSA/JACK для этой сборки. Проба 19.12.2026 (amd64): сборка 4 с, Pa_Initialize rc=0.
# Сторож после установки requirements.txt ниже роняет сборку, если PortAudio не поднимается.
ARG PORTAUDIO_SHA=e1b70d33aee67206aa2ab02883c2c3f130b1c29e
RUN git clone --filter=blob:none https://github.com/PortAudio/portaudio.git /tmp/portaudio && \
    cd /tmp/portaudio && \
    git checkout --quiet "${PORTAUDIO_SHA}" && \
    test "$(git rev-parse HEAD)" = "${PORTAUDIO_SHA}" && \
    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
        -DPA_BUILD_SHARED_LIBS=ON -DPA_USE_PULSEAUDIO=OFF -DPA_USE_SNDIO=OFF && \
    cmake --build build -j"$(nproc)" && \
    cmake --install build && \
    ldconfig && \
    cd / && rm -rf /tmp/portaudio && \
    ! ldd /usr/local/lib/libportaudio.so.2 | grep -E 'pulse|sndio'

# ============================================================================
# Python: окружение базы вместо системного pip (Lyrical, #6302)
# ============================================================================
# На Humble здесь стояло `pip3 install --upgrade pip "setuptools>=59.6.0,<68" wheel`. На Ubuntu 26.04 это первый
# отказ сборки: pip, setuptools и wheel поставлены Debian без RECORD, и pip не может их заменить
# (`uninstall-no-record-file: Cannot uninstall wheel 0.46.3`). Менять их и незачем: setuptools 78 и wheel 0.46 из
# apt - те, с которыми собран colcon Lyrical, а рамка setuptools<68 и на Humble давно не действовала (в боевом
# образе dev-e7b6db2 стоит 84.2.1).
# Пакеты pip идут в окружение базы (docker/base/Dockerfile.rtabmap, /opt/robbox-venv): оно видит модули Debian и
# пакеты ROS, но системного не удаляет. colcon в PATH - обёртка из того же окружения: узлы получают его шебанг и
# видят пакеты pip. Здесь только проверка, что база окружение дала. Без него `pip3 install` ниже упёрся бы в
# PEP 668, а узлы собрались бы под /usr/bin/python3 - без torch, vosk и ядра диалога.
RUN test "$(python3 -c 'import sys; print(sys.prefix)')" = "${VIRTUAL_ENV:?база без окружения pip}" && \
    test "$(command -v pip3)" = "${VIRTUAL_ENV}/bin/pip3" && \
    test "$(command -v colcon)" = "${VIRTUAL_ENV}/bin/colcon" && \
    python3 -c "import pip, setuptools, wheel; print('pip', pip.__version__, 'setuptools', setuptools.__version__, 'wheel', wheel.__version__)"

# ros2 в PATH - тоже из окружения базы. `ros2 launch` исполняет файл запуска внутри своего процесса, а
# /opt/ros/<дистрибутив>/bin/ros2 идёт на /usr/bin/python3 и пакетов окружения не видит. Файл запуска голоса
# (docker/sound/config/voice_assistant/voice_assistant_headless.launch.py) импортирует rob_box_core - ядро
# диалога, пакет pip. Проба 19.12.2026 в собранном образе: `ros2 launch` падал с
# `ModuleNotFoundError: No module named 'rob_box_core'` - контейнер голоса не стартовал бы вовсе.
# Обёртку ros2 и порядок PATH даёт база (#6392); здесь проверка после `source setup.sh`, как при старте
# контейнера: setup-скрипты ROS не должны вернуть вперёд /opt/ros/<дистрибутив>/bin с системным ros2.
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && \
    test "$(command -v ros2)" = "${VIRTUAL_ENV}/bin/ros2" && \
    ros2 pkg prefix rclpy > /dev/null

# ============================================================================
# Python зависимости
# ============================================================================
COPY requirements.txt /tmp/requirements.txt

# Сторожа после установки:
#   - numpy и scipy - пара из apt (/usr/lib/python3/dist-packages). Если зависимость притащит свой numpy в
#     окружение, сборка упадёт здесь, а не Silero на роботе;
#   - PortAudio поднимается без сервера PulseAudio (см. блок про PortAudio выше): модуль sounddevice зовёт
#     Pa_Initialize() на импорте, pyaudio - в PyAudio(). Звуковых устройств при сборке нет, это не мешает;
#     жалобы ALSA и JACK на их отсутствие (сотня строк) показываем только при отказе.
#   - torch импортируется на платформе образа, колесо - CPU (#2609: сборка с CUDA съедала 1,6 ГиБ памяти) и
#     считает matmul (на aarch64 он уже ломался, см. requirements.txt). Под Python 3.14 и arm64 колесо новое -
#     пусть первой об отказе узнает сборка, а не tts_node на роботе.
RUN --mount=type=cache,target=/root/.cache,sharing=locked \
    pip3 install --retries 5 --timeout 120 -r /tmp/requirements.txt && \
    python3 -c "import numpy, scipy, scipy.signal; apt = '/usr/lib/python3/dist-packages/'; assert numpy.__file__.startswith(apt) and scipy.__file__.startswith(apt), (numpy.__file__, scipy.__file__); print('numpy', numpy.__version__, 'scipy', scipy.__version__, '- пара из apt')" && \
    { python3 -c "import sounddevice, pyaudio; pyaudio.PyAudio().terminate(); print('PortAudio поднимается:', sounddevice.get_portaudio_version()[1])" 2>/tmp/portaudio_probe.err || { cat /tmp/portaudio_probe.err >&2; exit 1; }; } && \
    rm -f /tmp/portaudio_probe.err && \
    python3 -c "import torch, torchaudio; assert torch.version.cuda is None, torch.version.cuda; x = torch.arange(6.0).reshape(2, 3); assert (x @ x.T).shape == (2, 2); print('torch', torch.__version__, 'torchaudio', torchaudio.__version__, '- CPU-колесо, matmul работает')" && \
    rm /tmp/requirements.txt

# ============================================================================
# ReSpeaker драйверы (usb_4_mic_array и pixel_ring)
# ============================================================================
# pixel_ring (Lyrical, #6302): `python3 setup.py install` с setuptools из Ubuntu 26.04 падает
# (`AttributeError: install_layout`), ставим pip'ом. Именно --no-deps: так пакет стоит и в боевом образе Humble
# (dev-e7b6db2) - без spidev, поэтому `import pixel_ring` там падает, а respeaker_interface.py это ждёт и
# работает без него. С зависимостями пакет заработал бы и начал сам водить кольцо ReSpeaker - это смена
# поведения робота, а не перенос; включать отдельным решением (#6407).
RUN cd /tmp && \
    git clone --depth 1 https://github.com/respeaker/usb_4_mic_array.git && \
    cd usb_4_mic_array && \
    pip3 install --retries 5 --timeout 120 -r requirements.txt && \
    cp tuning.py /usr/local/bin/ && \
    cp dfu.py /usr/local/bin/ && \
    chmod +x /usr/local/bin/tuning.py /usr/local/bin/dfu.py && \
    cd /tmp && \
    git clone --depth 1 https://github.com/respeaker/pixel_ring.git && \
    cd pixel_ring && \
    pip3 install --no-deps --retries 5 --timeout 120 . && \
    cd / && rm -rf /tmp/usb_4_mic_array /tmp/pixel_ring

# ============================================================================
# udev правила для ReSpeaker USB device
# ============================================================================
RUN echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="2886", ATTR{idProduct}=="0018", MODE="0666", GROUP="audio"' \
    > /etc/udev/rules.d/60-respeaker.rules

# ============================================================================
# STT/TTS модели — БОЛЬШЕ НЕ ЗДЕСЬ (Ресурсный пак, Этап 3)
# ============================================================================
# Здесь была ступень скачивания Vosk (44 МиБ архив) + Silero v5 (139 МиБ —
# комментарий тут годами говорил «68 МБ», измерено 21.09.2026) + прогрев
# torch.hub. Удалена по docs/plans/2026-09-15-resource-pack.md §6.1/§7 Этап 3.
#
# Почему: сборка образа делала два сетевых запроса, и при недоступной сети
# падала целиком (цепочка `wget ... && unzip ... && test -f` без `|| true`),
# а ошибка тонула в стандартном выводе wget. Плюс ~227 МиБ моделей лежали в
# слое образа, который тянет каждый холодный `docker pull` на Vision Pi.
#
# Куда переехало: docker/vision/scripts/resource_pack/manifest.yaml, записи
# `vosk-ru-small` и `silero-tts-v5-ru`. Файлы кладёт на ХОСТ шаг деплоя
# «[Vision Pi] Ensure STT/TTS models», контейнер получает их bind-mount'ом
# `/opt/rob_box/models:/models:ro` (docker-compose.yaml, voice-assistant).
# Пути ВНУТРИ контейнера не изменились — stt_node.yaml:8 и tts_node.py:1853
# читают тот же `/models/...`, поэтому ни один Python-файл не правился.
#
# `mkdir -p /models` тоже не нужен: каталог создаёт bind-mount.
#
# Прогрев `torch.hub.load('snakers4/silero-models')` уехал вместе со ступенью
# и НЕ заменён ничем: это был fallback третьего уровня (tts_node.py:1874-1879)
# без pin на коммит, тянувший HEAD чужого репозитория. Если он сработает в
# рантайме — полезет в сеть на первом вызове. Судьба этого fallback'а —
# открытый вопрос плана §13.5, отдельным решением.

# ============================================================================
# Рабочее пространство /ws/install (audio_common_msgs - из apt, #6408)
# ============================================================================
# Раньше здесь собирался audio_common_msgs из `git clone -b ros2` без закрепа (плюс `rosdep update && rosdep install
# || true` - сеть на сборке): правка .msg в чужой ветке сменила бы хэш типа (на Lyrical он входит в ключ топика),
# и голос перестал бы слышать консоль quest, которая берёт пакет из apt. Теперь пакет в apt-слое выше, в /opt/ros.
# Собирать нечего, но /ws/install нужен: voice-assistant кладёт туда rob_box_*_msgs из образа msgs и уже на сборке
# читает его скрипты (`. /ws/install/setup.sh`). colcon на пустом /ws создаёт только скрипты setup.*.
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && \
    mkdir -p /ws/src && \
    cd /ws && \
    colcon build && \
    rm -rf /ws/build /ws/log && \
    test -f /ws/install/setup.sh && \
    test "$(ros2 pkg prefix audio_common_msgs)" = "/opt/ros/${ROS_DISTRO}"

RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc && \
    echo "source /ws/install/setup.bash" >> /root/.bashrc

ENV AUDIODEV=hw:ArrayUAC10,0
ENV ALSA_CARD=ArrayUAC10
ENV SOUND_PACK_DIR=/ws/sound_pack
ENV TTS_CACHE_DIR=/config/voice_assistant/tts_cache

WORKDIR /ws

# ARG из шапки файла внутри стадии не виден, пока его не объявить заново: без этой строки в файл годами
# писалось «Voice Base Image » без версии (так и в боевом образе Humble).
ARG BUILD_VERSION
RUN echo "Voice Base Image ${BUILD_VERSION}" > /voice_base_version.txt
