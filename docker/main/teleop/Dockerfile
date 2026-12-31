# syntax=docker/dockerfile:1
# Локальная сборка: docker build --build-arg BASE_IMAGE=localhost:5000/krikz/rob_box_base:ros2-zenoh \
#                               --build-arg MSGS_IMAGE=<образ docker/msgs/Dockerfile>
ARG BASE_IMAGE=ghcr.io/krikz/rob_box_base:ros2-zenoh-lyrical-latest

# Общий образ ROS-сообщений (docker/msgs/Dockerfile): src/rob_box_*_msgs
# компилируются ОДИН раз за прогон, а не в каждом образе (rosidl под qemu —
# 4-14 минут на пакет). Тег по хэшу пакетов вычисляет gen_build_matrix.py
# (docker/build-manifest.yaml: teleop -> msgs_image: true) и передаёт
# build-arg'ом; без него сборка падает сразу на имени образа.
# Нужен rob_box_dialog_msgs: джойстик говорит через speech_client.say ->
# SpeechRequest (ADR-0150 §6.1, PR-15 часть 15-0d, решение D8).
ARG MSGS_IMAGE=MSGS_IMAGE-build-arg-is-required
FROM ${MSGS_IMAGE} AS msgs

FROM ${BASE_IMAGE}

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

# Install joy node from ROS 2 packages and Serial dependencies
# nav2-msgs: отклик сервера стыковки, по нему сторож корпуса не считает стену за станцией преградой (#6302)
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get dist-upgrade -y && apt-get install -y \
    ros-${ROS_DISTRO}-joy \
    ros-${ROS_DISTRO}-joy-linux \
    ros-${ROS_DISTRO}-nav2-msgs \
    joystick \
    jstest-gtk \
    python3-serial \
    python3-pip \
    && rm -rf /var/lib/apt/lists/*
RUN rm -f /etc/apt/apt.conf.d/02proxy

# Рабочее пространство - /ws, как в остальных образах с msgs (quest, perception,
# telegram-bot): rob_box_dialog_msgs приходит готовым /ws/install из stage `msgs`.
# start_teleop.sh (его монтирует compose из репозитория) делает
# `source /workspace/install/setup.bash`, поэтому /workspace - ссылка на /ws:
# скрипт не правится и не зависит от порядка, в котором обновятся образ и репозиторий.
WORKDIR /ws
COPY --from=msgs /ws/install /ws/install
RUN ln -s /ws /workspace

# Ядро диалога (rob_box_core: speech_client, Utterance, expression_client) - пакет по пину (#4932 шаг 5, ADR-0167),
# тот же тег, что у voice-assistant и остальных образов (равенство пинов сверяет
# tests/unit/docker/test_dialog_core_pin_agreement.py). До шага 5 - копия src/rob_box_core, собранная colcon'ом.
# pip3 базы — venv /opt/robbox-venv (им же colcon собирает узлы и их же python3 зовёт ros2): ядро ложится туда,
# проверка - «не из /ws», а не конкретный каталог (сборка 50963127245 показала путь venv).
# --no-deps: телеопу нужны модули ядра на stdlib, зависимости пакета (openai, httpx, pydantic) - нет; импорт ниже
# это проверяет: тег, которому понадобится зависимость, уронит сборку, а не джойстик на роботе. Слой до COPY
# пакетов робота: правка teleop не перекачивает ядро.
RUN pip3 install --break-system-packages --no-cache-dir --no-deps --retries 5 --timeout 120 \
        "rob-box-dialog-core @ git+https://github.com/krikz/rob_box_dialog_core@v0.7.384" && \
    cd / && python3 -c \
        "import rob_box_core.speech_client, rob_box_core.utterance, rob_box_core.expression_client, rob_box_core as c; print(c.__file__); assert '/ws/' not in c.__file__, c.__file__"
# rob_box_nav_common (#4932): остановка FollowPath, ворота подписки и адаптер tf2 сторожей - переехали из ядра.
COPY src/rob_box_nav_common /ws/src/rob_box_nav_common
# Copy workspace source (пакет rob_box_teleop)
COPY --chown=ros2:ros2 src/rob_box_teleop /ws/src/rob_box_teleop

# Build workspace
# НЕ используем --symlink-install (ретро 14.08 t_7d6b4b65): при symlink-install
# install(PROGRAMS ...) создаёт symlink на ИСХОДНИК из git, а joystick_control_node.py
# в репо имеет mode 100644 (не executable, коммит 9ec4f554 24.07) → ros2 run
# не находит executable (get_executable_paths требует os.access X_OK) →
# crash-loop 'No executable found'. Без --symlink-install install(PROGRAMS)
# копирует файл и ставит +x (как voice_assistant в production image).
# `. /ws/install/setup.sh` - IDL-пакеты из stage `msgs`: colcon видит зависимость
# rob_box_dialog_msgs, но не собирает её (нет в --packages-select).
# Последняя проверка - ровно тот путь, который source'ит start_teleop.sh: если
# раскладка рабочего пространства изменится, сборка упадёт здесь, а не на роботе.
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && \
    . /ws/install/setup.sh && \
    cd /ws && \
    colcon build \
        --packages-select rob_box_nav_common rob_box_teleop \
        --cmake-args -DCMAKE_BUILD_TYPE=Release && \
    test -f /workspace/install/setup.bash && \
    test ! -e /ws/install/rob_box_core && \
    . /ws/install/setup.sh && python3 -c \
        "import rob_box_teleop.joystick_control_node, rob_box_core.speech_client as s; assert '/ws/' not in s.__file__, s.__file__" && \
    python3 -c "from nav2_msgs.action import DockRobot; print(DockRobot.Impl.FeedbackMessage)"

WORKDIR /ws

# Default command will be overridden by docker-compose
CMD ["bash"]
