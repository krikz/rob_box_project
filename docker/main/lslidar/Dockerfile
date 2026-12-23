# LSLIDAR N10 Driver для ROS 2 Humble
# Использует базовый образ PCL с предустановленными зависимостями для облаков точек
# Локальная сборка: docker build --build-arg BASE_IMAGE=rob_box_base:pcl
#
# Сборочный шов (docs/plans/2026-09-15-builder-runtime-seam.md, §3 п.6, этап 5,
# §4.3 вариант «б» — ЛОКАЛЬНАЯ builder-стадия).
#
# ЧТО РЕАЛЬНО УХОДИТ ИЗ РАНТАЙМА этим швом:
#   - ros-lyrical-rosidl-default-generators (кодогенератор .msg → .c/.cpp/.py)
#   - ros-lyrical-ament-cmake (build-система)
#   - libboost-dev, libboost-thread-dev (заголовки Boost; в рантайме нужна
#     только разделяемая библиотека, см. libboost-thread1.90.0 ниже)
#   - /ws/src с клоном github.com/Lslidar/lslidar_ros2_driver и /ws/build
#
# Плюс изоляция сетевой зависимости: `git clone` с github.com/Lslidar живёт
# только в builder-стадии — это и есть заявленный смысл этапа 5 плана.
#
# ЧТО НЕ УХОДИТ (план §2.1): компилятор, cmake, colcon, git наследуются от
# ghcr.io/krikz/rob_box_base:pcl (через ros:lyrical-ros-base) и остаются в
# рантайме — обе стадии на одном BASE_IMAGE. Образ НЕ «без компилятора».
ARG BASE_IMAGE=ghcr.io/krikz/rob_box_base:pcl

# ============================================================
# Stage 1: builder — тулчейн, git clone драйвера, colcon build
# ============================================================
FROM ${BASE_IMAGE} AS builder

ARG APT_PROXY=""

# apt-cacher-ng на build-хосте. Раннер передаёт APT_PROXY этому сервису
# ("L-Build Pi Services.yml", build-lslidar), но Dockerfile его никогда
# не объявлял — build-arg молча игнорировался, apt ходил напрямую в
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

# Все необходимые рантайм-пакеты (rmw-zenoh-cpp, PCL, diagnostic-updater,
# libpcap, boost) уже установлены в базовом образе. Здесь — только то, что
# нужно дополнительно ДЛЯ СБОРКИ драйвера.
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get dist-upgrade -y && apt-get install -y \
    ros-lyrical-rosidl-default-generators \
    ros-lyrical-rosidl-default-runtime \
    ros-lyrical-builtin-interfaces \
    ros-lyrical-std-msgs \
    ros-lyrical-sensor-msgs \
    ros-lyrical-ament-cmake \
    libboost-dev \
    libboost-thread-dev \
    && rm -rf /var/lib/apt/lists/*

# Создаём рабочее пространство
WORKDIR /ws/src

# Клонируем LSLIDAR N10 драйвер (ветка M10P/N10P для N10)
RUN git clone --depth 1 -b M10P/N10P https://github.com/Lslidar/lslidar_ros2_driver.git

# Lyrical (#6302): в ament_cmake 2.8 функции ament_target_dependencies нет (в Kilted она устарела, в Lyrical удалена —
# в пакете ament_cmake_target_dependencies остался только ament_get_recursive_properties.cmake). Драйвер зовёт её один
# раз, и сборка падала: CMake Error «Unknown CMake command "ament_target_dependencies"». Тот же вызов — через цели,
# которые эти пакеты экспортируют сами (сигнатура без PUBLIC/PRIVATE, как у target_link_libraries строкой выше).
# Ветка M10P/N10P не меняется с 2023 г. (8bb760c8f6); правка написана под её текст: другой коммит драйвера или другой
# текст строки — сборка остановится здесь, а не соберёт драйвер без зависимостей.
ARG LSLIDAR_DRIVER_COMMIT=8bb760c8f66c1b6964caaf3cf6f7a2a0ea24cefa
RUN test "$(git -C lslidar_ros2_driver rev-parse HEAD)" = "$LSLIDAR_DRIVER_COMMIT" && \
    f=lslidar_ros2_driver/lslidar_driver/CMakeLists.txt && \
    sed -i 's/^ament_target_dependencies(lslidar_driver_node rclcpp std_msgs lslidar_msgs sensor_msgs diagnostic_updater pcl_conversions)$/target_link_libraries(lslidar_driver_node rclcpp::rclcpp ${std_msgs_TARGETS} ${lslidar_msgs_TARGETS} ${sensor_msgs_TARGETS} diagnostic_updater::diagnostic_updater pcl_conversions::pcl_conversions)/' "$f" && \
    grep -qxF 'target_link_libraries(lslidar_driver_node rclcpp::rclcpp ${std_msgs_TARGETS} ${lslidar_msgs_TARGETS} ${sensor_msgs_TARGETS} diagnostic_updater::diagnostic_updater pcl_conversions::pcl_conversions)' "$f" && \
    ! grep -rq ament_target_dependencies lslidar_ros2_driver

# Остановка (#6302). Драйвер ставит свой обработчик SIGINT (my_hander в lslidar_driver.cc): печать номера сигнала и
# abort(). Любая остановка узла кончалась SIGABRT с дампом памяти (для launch — «process has died … exit code -6»).
# Убрать обработчик мало: rclcpp ловит SIGINT, но цикл чтения порта (receive_data → polling) rclcpp::ok() не смотрит и
# без данных от лидара не выходит никогда. Поэтому обработчик остаётся, только вместо abort() — _exit(0): выход сразу,
# как и был, но с кодом 0 и без дампа. Узел ничего не пишет на диск, сессию zenoh роутер закрывает по разрыву — как и
# после abort(). Замер 20.12.2026 (образ Lyrical amd64, порт — pty без данных): как было — код 134 (2 из 2); без
# обработчика — процесс жив и через 10 с после SIGINT; с _exit(0) — код 0 сразу (2 из 2). Правка — под текст коммита
# 8bb760c8f6: abort() в файле ровно один, в обработчике; иначе сборка остановится здесь.
RUN f=lslidar_ros2_driver/lslidar_driver/src/lslidar_driver.cc && \
    test "$(grep -c 'abort();' "$f")" = 1 && \
    sed -i 's/abort();/_exit(0);/' "$f" && \
    test "$(grep -c '_exit(0);' "$f")" = 1 && \
    ! grep -q 'abort()' "$f"

# Время и углы лучей (#7044): драйвер писал время лучей задом наперёд, ставил их мимо измеренных углов (до 1,2°) и
# падал от пакета без единой точки. Что именно и с какими числами — в шапке scan_rays.patch. git apply накладывает
# правку целиком или никак, под текст того же закреплённого коммита; итог проверяется по трём строкам, на которых она
# держится: знак времени луча, сетка из самих лучей, один владелец у памяти пакета (было пять delete, стало четыре).
COPY lslidar/scan_rays.patch /tmp/scan_rays.patch
RUN f=lslidar_ros2_driver/lslidar_driver/src/lslidar_driver.cc && \
    test "$(grep -c 'delete packet_bytes;' "$f")" = 5 && \
    git -C lslidar_ros2_driver apply --verbose /tmp/scan_rays.patch && \
    grep -qF 'scan->time_increment = -scan_time / (last + 1);' "$f" && \
    grep -qF 'const double step = (points[last].degree + 360 - points[first].degree) / (last - first);' "$f" && \
    test "$(grep -c 'delete packet_bytes;' "$f")" = 4

# Порт больше не лидара (#7061): после сброса USB адаптер мог получить другой номер ttyACM, а драйвер вечно открывал
# прежний. 30 с без целого пакета — выход с кодом 1, контейнер поднимается заново и находит адаптер по USB-номеру.
# Подробно и с числами — в шапке port_lost.patch. Проверяем обе половины: метку целого пакета (на старте и у каждого
# пакета) и сам выход.
COPY lslidar/port_lost.patch /tmp/port_lost.patch
RUN f=lslidar_ros2_driver/lslidar_driver/src/lslidar_driver.cc && \
    git -C lslidar_ros2_driver apply --verbose /tmp/port_lost.patch && \
    test "$(grep -c 'last_packet = std::chrono::steady_clock::now();' "$f")" = 2 && \
    test "$(grep -c '_exit(1);' "$f")" = 1

# Собираем все пакеты из репозитория
# ВАЖНО: конфиги и скрипты НЕ копируются в образ!
# Они монтируются через volumes в docker-compose.yaml:
# - ./config:/config/shared:ro (общие конфиги: zenoh)
# - ./lslidar/config:/config/lslidar:ro (конфиги lslidar)
# - ./lslidar/scripts:/scripts:ro (скрипт запуска)
#
# УБРАН --symlink-install (урок пилота led_matrix, распространённый здесь на
# ament_cmake и проверенный экспериментально в базовом ros2-zenoh образе):
# с этим флагом colcon кладёт в /ws/install не файлы, а symlink'и наружу —
#   install/<pkg>/share/<pkg>/package.xml      -> /ws/src/<pkg>/package.xml
#   install/<pkg>/share/<pkg>/local_setup.bash -> /ws/build/<pkg>/...
# Через шов идёт только /ws/install, а /scripts/start_lslidar.sh делает
# `source /ws/install/setup.bash` — без /ws/build это битые ссылки.
# --parallel-workers 1 --executor sequential сохранены (ограничение памяти
# на сборочном хосте под qemu).
WORKDIR /ws
SHELL ["/bin/bash", "-c"]
RUN source /opt/ros/lyrical/setup.bash && \
    colcon build --parallel-workers 1 --executor sequential

# ============================================================
# Stage 2: runtime — та же база, БЕЗ генераторов, ament-cmake и Boost-заголовков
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

# Рантайм-зависимости драйвера. БЕЗ rosidl-генераторов, ament-cmake и
# -dev-пакетов Boost.
# libboost-thread1.90.0 — разделяемая библиотека, к которой линкуется драйвер
# (раньше приходила транзитивно вместе с libboost-thread-dev). Версия в имени
# пакета — жёсткая: Boost по умолчанию в Ubuntu 26.04 resolute (база Lyrical) —
# 1.90 (libboost-thread-dev 1.90.0.1ubuntu3). На jammy (Humble) было 1.74.0,
# в resolute такого пакета нет — apt падал «Unable to locate package» (#6302).
# Сменится Boost по умолчанию — имя придётся обновить; проверка ниже (ldd после
# COPY) не даст собрать образ, в котором драйвер не находит свою .so.
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get dist-upgrade -y && apt-get install -y \
    ros-lyrical-rosidl-default-runtime \
    ros-lyrical-builtin-interfaces \
    ros-lyrical-std-msgs \
    ros-lyrical-sensor-msgs \
    libboost-thread1.90.0 \
    && rm -rf /var/lib/apt/lists/*

# colcon workspace из builder-стадии — единственный продукт сборки, который
# обязан пересечь шов (план §2.2). Клон драйвера (/ws/src) и /ws/build
# в рантайм не попадают.
COPY --from=builder /ws/install /ws/install

# Шов builder → рантайм: каждая программа и библиотека драйвера находит свои .so. Без этой проверки
# пропавшая библиотека (как libboost-thread при смене дистрибутива) всплывает только при старте узла на плате.
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN source /opt/ros/lyrical/setup.bash && source /ws/install/setup.bash && \
    missing="$( { find /ws/install -type f \( -name '*.so*' -o -perm -u+x \) -exec ldd {} + 2>/dev/null || true; } \
        | { grep 'not found' || true; } | sort -u)" && \
    if [ -n "$missing" ]; then echo "lslidar: не найдены библиотеки:" >&2; echo "$missing" >&2; exit 1; fi

# Сторож старта (#6302). Контейнер стартует `exec ros2 launch /config/lslidar/lslidar_headless_launch.py`
# (start_lslidar.sh); файл запуска в образ не копируется — его монтирует compose из docker/main/config/lslidar.
# Здесь тот же файл подключается из контекста сборки (docker/main) только на время этой команды и читается тем
# `ros2`, которым пойдёт старт: файл запуска или его импорт, которых этот интерпретатор не видит, роняют сборку,
# а не контейнер на плате (так падал голос на Lyrical — находка Зуба, доска KEK 20:02Z). --show-args только читает
# описание запуска, узлы не стартуют. `ros2 pkg executables` — что узел, который файл запускает, установлен.
RUN --mount=type=bind,source=config/lslidar,target=/config/lslidar \
    source /opt/ros/lyrical/setup.bash && source /ws/install/setup.bash && \
    ros2 launch /config/lslidar/lslidar_headless_launch.py --show-args >/dev/null && \
    ros2 pkg executables lslidar_driver | grep -x 'lslidar_driver lslidar_driver_node' >/dev/null

WORKDIR /ws

# Entrypoint монтируется из volume: /scripts/start_lslidar.sh
CMD ["/scripts/start_lslidar.sh"]
