# Dockerfile для ROS2 Control Manager с VESC Hardware Interface
# Этот контейнер запускает controller_manager который загружает VescSystemHardwareInterface
#
# VESC Nexus работает как hardware_interface плагин внутри controller_manager,
# а НЕ как отдельная нода!
#
# Сборочный шов (docs/plans/2026-09-15-builder-runtime-seam.md, §3 п.2, §4.3
# вариант «б» — ЛОКАЛЬНАЯ builder-стадия). Общий builder-образ на пару
# vesc_nexus↔ros2_control (§4.3, отступление от варианта «б») здесь НЕ сделан:
# он требует нового CI-job'а и правки L-Build workflow, что выходит за границы
# этой карточки. Дублирующая компиляция vesc_msgs/vesc_nexus между двумя
# образами сохраняется.
#
# ЧТО РЕАЛЬНО УХОДИТ ИЗ РАНТАЙМА этим швом:
#   - ros-lyrical-rosidl-default-generators (кодогенератор .msg → .c/.cpp/.py)
#   - test_depend-пакеты, которые rosdep тянет по package.xml трёх пакетов
#     (ament_lint_auto, ament_lint_common + ament_cmake_*-линтеры)
#   - build-зависимости, которые rosdep ставит по <build_depend>/<buildtool_depend>
#   - /ws/src и /ws/build (исходники vesc_nexus + meshes/STL из rob_box_description
#     и объектные файлы сборки)
#
# ЧТО НЕ УХОДИТ (план §2.1): компилятор и colcon/rosdep наследуются от
# ghcr.io/krikz/rob_box_base:rtabmap и остаются в рантайме — обе стадии на
# одном BASE_IMAGE. Образ НЕ «без компилятора».

# ВАЖНО: Используем rtabmap базовый образ вместо минимального ros2-zenoh
# rtabmap базируется на полном ROS2 с всеми необходимыми библиотеками для компиляции
ARG BASE_IMAGE=ghcr.io/krikz/rob_box_base:rtabmap
# Версия сборки для инвалидации кеша при изменении зависимостей
ARG BUILD_VERSION=2025-10-12-rtabmap
ARG VESC_NEXUS_SHA=unknown

# ============================================================
# Stage 1: builder — тулчейн + rosdep + colcon build
# ============================================================
FROM ${BASE_IMAGE} AS builder

ARG BUILD_VERSION
ARG APT_PROXY=""

# apt-cacher-ng на build-хосте. Раннер передаёт APT_PROXY этому сервису
# ("L-Build Pi Services.yml", build-ros2-control), но Dockerfile его
# никогда не объявлял — build-arg молча игнорировался, apt ходил напрямую в
# packages.ros.org. Та же дыра, что чинил коммит dc7ed68a2 в пилоте led_matrix;
# multi-stage удваивает число apt-get update, поэтому нужен в ОБЕИХ стадиях.
# Разбор host/port через подстановку параметров, без `echo | sed` — pipe в RUN
# даёт hadolint DL4006.
RUN if [ -n "$APT_PROXY" ]; then \
        PROXY_HOSTPORT="${APT_PROXY#*://}"; \
        PROXY_HOSTPORT="${PROXY_HOSTPORT%%/*}"; \
        PROXY_HOST="${PROXY_HOSTPORT%%:*}"; \
        PROXY_PORT="${PROXY_HOSTPORT##*:}"; \
        if [ "$PROXY_PORT" = "$PROXY_HOST" ]; then PROXY_PORT=3142; fi; \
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

# Принудительная инвалидация кеша для слоев установки
RUN echo "Build version: ${BUILD_VERSION}"

# Сборочные зависимости. rosidl-default-generators ставится ТОЛЬКО здесь.
# Остальное нужно и на сборке (заголовки), и в рантайме — дублируется в Stage 2.
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get dist-upgrade -y && apt-get install -y \
    # ROS 2 message generation: генератор — build-only
    ros-lyrical-rosidl-default-generators \
    ros-lyrical-rosidl-default-runtime \
    # ROS2 Control (ros-base уже в базовом образе)
    ros-lyrical-ros2-control \
    ros-lyrical-ros2-controllers \
    ros-lyrical-controller-manager \
    ros-lyrical-hardware-interface \
    ros-lyrical-pluginlib \
    && rm -rf /var/lib/apt/lists/*

# Рабочая директория
WORKDIR /ws
RUN mkdir -p src

# Сборка — четырьмя слоями, от редко меняющегося к часто меняющемуся (#6302, сборка 50625489112): правка одного
# URDF/xacro пересобирала всё одним RUN — apt и rosdep (~4,4 мин под эмуляцией), vesc_msgs (3:07), vesc_nexus (3:28)
# и rob_box_description (18 с), 11 минут. Теперь каждый слой пересобирается, только когда меняется его вход:
#   1. зависимости — только по package.xml трёх пакетов;
#   2. vesc_msgs;
#   3. vesc_nexus — и при смене SHA субмодуля (VESC_NEXUS_SHA);
#   4. rob_box_description.
# vesc_msgs и vesc_nexus копируются из одного чекаута сабмодуля src/vesc_nexus — заголовки одной ревизии.

# Явно задаём ROS_DISTRO для rosidl_generator_rs (Rust IDL)
ENV ROS_DISTRO=lyrical

# --- 1. Зависимости: rosdep читает только package.xml, исходники ему не нужны.
COPY src/vesc_nexus/src/vesc_msgs/package.xml /ws/src/vesc_msgs/package.xml
COPY src/vesc_nexus/src/vesc_nexus/package.xml /ws/src/vesc_nexus/package.xml
COPY src/rob_box_description/package.xml /ws/src/rob_box_description/package.xml
# apt-get update ОБЯЗАТЕЛЕН перед rosdep: apt-блок выше заканчивается
# `rm -rf /var/lib/apt/lists/*`, а rosdep install внутри вызывает
# `apt-get install` — без списков он падает с «Unable to locate package»
# (реально поймано на katana, run 35617451547, build-ros2-control:
# E: Unable to locate package ros-lyrical-xacro). До шва этого не было
# видно: xacro ставился явным apt-блоком, и rosdep'у нечего было
# доустанавливать. Там, где rosdep стоит с `|| true`, эта же дыра молча
# превращала его в no-op.
# dist-upgrade перед rosdep — одна синхронизация ROS на образ (#6351, tests/unit/docker/test_ros_single_sync.py): слой
# берётся из кеша отдельно от apt-блока выше, и без него rosdep мог бы доставить пакет другой синхронизации, чем ядро.
RUN . /opt/ros/lyrical/setup.sh && \
    apt-get update && \
    DEBIAN_FRONTEND=noninteractive apt-get dist-upgrade -y && \
    rosdep update && \
    rosdep install --from-paths src --ignore-src -r -y \
        --skip-keys "rviz2 joint_state_publisher joint_state_publisher_gui serial_driver" && \
    rm -rf /var/lib/apt/lists/*

# УБРАН --symlink-install (урок пилота led_matrix, распространённый здесь на
# ament_cmake и проверенный экспериментально в базовом ros2-zenoh образе):
# с этим флагом colcon кладёт в /ws/install не файлы, а symlink'и наружу —
#   install/<pkg>/share/<pkg>/package.xml      -> /ws/src/<pkg>/package.xml
#   install/<pkg>/share/<pkg>/urdf, meshes     -> /ws/src/rob_box_description/...
#   install/<pkg>/share/<pkg>/local_setup.bash -> /ws/build/<pkg>/...
# Через шов идёт только /ws/install: без /ws/src URDF/xacro у
# rob_box_description оказались бы битыми ссылками, а без /ws/build ломается
# сам `source /ws/install/setup.bash`. Без флага colcon кладёт настоящие копии.
# Каждый следующий colcon build находит уже собранные пакеты в /ws/install.

# --- 1б. pal_statistics с опросом 200 Гц вместо 2000 Гц (#6302, доска KEK 17:07Z). Менеджер 6.14 безусловно
# запускает два потока публикации статистики (introspection и ~/statistics, controller_manager.cpp строки 762, 765),
# а поток pal_statistics ждёт данных опросом `rclcpp::WallRate rate(2000)` — 2000 пробуждений в секунду на поток, даже
# без подписчиков (публикует он только при них). На Main Pi эти два потока ели вдвое больше ЦП, чем сам цикл колёс
# (top -H 17:05Z: по 3:00 за час против 0:54 у RT-потока), на ПК — 7,8 % ядра против 2,1 % с правкой. Пересобираем
# библиотеку ТОЙ ЖЕ версии, меняя одну константу в .cpp; заголовки сверяются с установленными (раскладка классов та
# же — controller_manager собран против них). Сменилась версия пакета в apt — сборка стоит: обнови версию и sha256.
# Опрос 200 Гц: статистика уходит не позже чем через 5 мс после цикла (цикл — 20 мс).
ARG PAL_STATISTICS_VERSION=2.8.2
ARG PAL_STATISTICS_SHA256=a05368e58e3fd8c428a165f238c7a7e11b9368a985717b8acb7c353c83677021
RUN installed="$(dpkg-query -W -f='${Version}' ros-lyrical-pal-statistics)" && \
    case "$installed" in \
        "$PAL_STATISTICS_VERSION"-*) ;; \
        *) echo "pal_statistics: в образе $installed, закреплена $PAL_STATISTICS_VERSION — обнови" \
                "PAL_STATISTICS_VERSION и PAL_STATISTICS_SHA256" >&2; exit 1 ;; \
    esac && \
    curl -fsSL --retry 5 --retry-delay 3 -o /tmp/pal_statistics.tar.gz \
        "https://codeload.github.com/pal-robotics/pal_statistics/tar.gz/refs/tags/$PAL_STATISTICS_VERSION" && \
    echo "$PAL_STATISTICS_SHA256  /tmp/pal_statistics.tar.gz" | sha256sum -c - && \
    mkdir -p /ws_pal/src && \
    tar -xzf /tmp/pal_statistics.tar.gz -C /ws_pal/src --strip-components=1 \
        "pal_statistics-$PAL_STATISTICS_VERSION/pal_statistics" && \
    sed -i 's/rclcpp::WallRate rate(2000);/rclcpp::WallRate rate(200);/' \
        /ws_pal/src/pal_statistics/src/pal_statistics.cpp && \
    grep -q 'rclcpp::WallRate rate(200);' /ws_pal/src/pal_statistics/src/pal_statistics.cpp && \
    for header in $(cd /ws_pal/src/pal_statistics/include && find . -name '*.hpp'); do \
        cmp -s "/ws_pal/src/pal_statistics/include/$header" "/opt/ros/lyrical/include/pal_statistics/$header" || \
            { echo "pal_statistics: заголовок $header не тот, что установлен" >&2; exit 1; }; \
    done && \
    . /opt/ros/lyrical/setup.sh && \
    cd /ws_pal && \
    colcon build --packages-select pal_statistics --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF && \
    strip --strip-unneeded /ws_pal/install/pal_statistics/lib/libpal_statistics.so && \
    rm -rf /tmp/pal_statistics.tar.gz /ws_pal/build /ws_pal/log

# --- 2. vesc_msgs (vesc_nexus — отдельный репозиторий, пакеты в vesc_nexus/src/).
COPY src/vesc_nexus/src/vesc_msgs /ws/src/vesc_msgs
RUN . /opt/ros/lyrical/setup.sh && \
    colcon build \
    --packages-select vesc_msgs \
    --cmake-args \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

# --- 3. vesc_nexus. Инвалидация кэша при изменении субмодуля vesc_nexus. ARG объявлен здесь, а не в начале стадии:
# аргумент сборки участвует в ключе кеша всех RUN после своего объявления, и смена SHA пересобирала бы слои 1–2.
ARG VESC_NEXUS_SHA
RUN echo "Building with vesc_nexus SHA: ${VESC_NEXUS_SHA}"
COPY src/vesc_nexus/src/vesc_nexus /ws/src/vesc_nexus
RUN . /opt/ros/lyrical/setup.sh && \
    colcon build \
    --packages-select vesc_nexus \
    --cmake-args \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

# --- 4. rob_box_description (URDF с ros2_control блоком) — меняется чаще всех, поэтому последним.
COPY src/rob_box_description /ws/src/rob_box_description
RUN . /opt/ros/lyrical/setup.sh && \
    colcon build \
    --packages-select rob_box_description \
    --cmake-args \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

# ============================================================
# Stage 2: runtime — та же база, БЕЗ rosidl-генераторов и build-зависимостей
# ============================================================
FROM ${BASE_IMAGE}

ARG APT_PROXY=""

# apt-cacher-ng — см. комментарий в builder-стадии. Нужен в ОБЕИХ стадиях.
RUN if [ -n "$APT_PROXY" ]; then \
        PROXY_HOSTPORT="${APT_PROXY#*://}"; \
        PROXY_HOSTPORT="${PROXY_HOSTPORT%%/*}"; \
        PROXY_HOST="${PROXY_HOSTPORT%%:*}"; \
        PROXY_PORT="${PROXY_HOSTPORT##*:}"; \
        if [ "$PROXY_PORT" = "$PROXY_HOST" ]; then PROXY_PORT=3142; fi; \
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

# Метаданные
LABEL org.opencontainers.image.title="ROS2 Control Manager with VESC"
LABEL org.opencontainers.image.description="Controller Manager with VescSystemHardwareInterface for 4-wheel robot"
LABEL org.opencontainers.image.source="https://github.com/krikz/rob_box_project"

# Рантайм-зависимости. БЕЗ ros-lyrical-rosidl-default-generators — см. шапку.
#
# rclcpp-lifecycle, std-msgs и robot-state-publisher перечислены явно: раньше
# они попадали в образ неявно, через `rosdep install` по package.xml
# (vesc_nexus: rclcpp, rclcpp_lifecycle, hardware_interface, pluginlib,
# vesc_msgs, controller_manager; vesc_msgs: std_msgs, rosidl_default_runtime;
# rob_box_description: robot_state_publisher, xacro — остальные exec_depend
# гасятся --skip-keys). В рантайм-стадии rosdep не гоняется, поэтому неявное
# стало явным — иначе класс регрессии из плана §10: падение на роботе, не в CI.
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get dist-upgrade -y && apt-get install -y \
    # CAN утилиты
    can-utils \
    iproute2 \
    net-tools \
    # rosidl: только runtime-часть (typesupport .so)
    ros-lyrical-rosidl-default-runtime \
    # ROS2 Control (ros-base уже в базовом образе)
    ros-lyrical-ros2-control \
    ros-lyrical-ros2-controllers \
    ros-lyrical-controller-manager \
    ros-lyrical-hardware-interface \
    ros-lyrical-pluginlib \
    # Контроллеры
    ros-lyrical-diff-drive-controller \
    ros-lyrical-joint-state-broadcaster \
    ros-lyrical-joint-trajectory-controller \
    # Утилиты
    ros-lyrical-xacro \
    ros-lyrical-ros2controlcli \
    # exec-зависимости пакетов, ранее приходившие через rosdep
    ros-lyrical-rclcpp-lifecycle \
    ros-lyrical-std-msgs \
    ros-lyrical-robot-state-publisher \
    && rm -rf /var/lib/apt/lists/*

# colcon workspace из builder-стадии — единственный продукт сборки, который
# обязан пересечь шов (план §2.2). /ws/src и /ws/build не копируются.
COPY --from=builder /ws/install /ws/install

# pal_statistics с опросом 200 Гц (слой 1б builder-стадии) — поверх пакетной библиотеки той же версии. Версия пакета
# в рантайме сверяется ниже: другая синхронизация apt здесь и в builder — сборка стоит.
ARG PAL_STATISTICS_VERSION=2.8.2
COPY --from=builder /ws_pal/install/pal_statistics/lib/libpal_statistics.so /opt/ros/lyrical/lib/libpal_statistics.so
RUN installed="$(dpkg-query -W -f='${Version}' ros-lyrical-pal-statistics)" && \
    case "$installed" in \
        "$PAL_STATISTICS_VERSION"-*) ;; \
        *) echo "pal_statistics: в рантайме $installed, собрана $PAL_STATISTICS_VERSION" >&2; exit 1 ;; \
    esac && \
    { dpkg --verify ros-lyrical-pal-statistics > /tmp/pal-verify.txt || true; } && \
    grep -q '/opt/ros/lyrical/lib/libpal_statistics.so$' /tmp/pal-verify.txt && \
    rm /tmp/pal-verify.txt && \
    echo "OK: libpal_statistics.so $PAL_STATISTICS_VERSION с опросом 200 Гц (dpkg видит замену)"

# Проверка сборки в рантайм-образе (#6302, условие Мотора): пакет находится, плагин железа зарегистрирован в индексе
# pluginlib, а его библиотека грузится со всеми зависимостями (dlopen с RTLD_NOW — нехватка символа другой
# синхронизации ROS валит сборку здесь, а не запуск ros2-control на роботе).
RUN . /opt/ros/lyrical/setup.sh && . /ws/install/setup.sh && \
    prefix="$(ros2 pkg prefix vesc_nexus)" && \
    test -f "$prefix/share/ament_index/resource_index/hardware_interface__pluginlib__plugin/vesc_nexus" && \
    grep -q 'name="vesc_nexus/VescSystemHardwareInterface"' "$prefix/share/vesc_nexus/vesc_nexus_plugins.xml" && \
    python3 -c 'import ctypes, sys; ctypes.CDLL(sys.argv[1])' \
        "$prefix/lib/libvesc_hardware_interface.so" && \
    python3 -c 'import ctypes, sys; ctypes.CDLL(sys.argv[1])' \
        /opt/ros/lyrical/lib/libcontroller_manager.so && \
    echo "OK: vesc_nexus в $prefix, плагин vesc_nexus/VescSystemHardwareInterface грузится"

WORKDIR /ws

# Source workspace
RUN echo "source /opt/ros/lyrical/setup.bash" >> /root/.bashrc && \
    echo "source /ws/install/setup.bash" >> /root/.bashrc

# ROS2 и Zenoh environment variables
# ROS_DISTRO дублирует builder-стадию: базовый образ rtabmap его не задаёт,
# а одностадийная версия этого файла выставляла его в итоговом образе.
ENV ROS_DISTRO=lyrical
ENV ROS_DOMAIN_ID=0
ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp
ENV RUST_LOG=zenoh=info
ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ENV ZENOH_SESSION_CONFIG_URI=/tmp/zenoh_session_config.json5

# Проверки здоровья в образе нет: она записана в compose службы — один источник (#5516).
# Прежняя строка HEALTHCHECK звала команду ros2: проба запускала бы демон ros2cli в контейнере.
# Compose её перекрывал, и строка годами расходилась с тем, что проверяется на самом деле.

# Команда запуска будет переопределена в docker-compose через startup script
CMD ["bash", "-c", "echo 'Use docker-compose to start this container'"]
