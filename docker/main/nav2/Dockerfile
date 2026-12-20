# Nav2 Navigation Stack для Main Pi
# Автономная навигация с планированием пути и избежанием препятствий
# issue #1497 / t_31c93faa: на lyrical-ветке base-тег суффиксируется -lyrical-latest,
# чтобы docker pull не возвращал humble-base из общего GHCR-пакета
ARG BASE_IMAGE=ghcr.io/krikz/rob_box_base:ros2-zenoh-lyrical-latest
FROM ${BASE_IMAGE}

LABEL org.opencontainers.image.title="Nav2 Navigation Stack"
LABEL org.opencontainers.image.description="ROS2 Nav2 для автономной навигации rob_box"
LABEL org.opencontainers.image.authors="krikz"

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

# Установка Nav2 пакетов
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get dist-upgrade -y && apt-get install -y \
    # Nav2 Core
    ros-${ROS_DISTRO}-nav2-bt-navigator \
    ros-${ROS_DISTRO}-nav2-lifecycle-manager \
    # Costmaps (локальная и глобальная)
    ros-${ROS_DISTRO}-nav2-costmap-2d \
    # Планировщик пути
    ros-${ROS_DISTRO}-nav2-planner \
    ros-${ROS_DISTRO}-nav2-navfn-planner \
    # Контроллер (следование по траектории)
    ros-${ROS_DISTRO}-nav2-controller \
    ros-${ROS_DISTRO}-nav2-dwb-controller \
    ros-${ROS_DISTRO}-nav2-regulated-pure-pursuit-controller \
    # Поведения (recovery behaviors - переименован из recoveries в behaviors)
    ros-${ROS_DISTRO}-nav2-behaviors \
    # Локализация
    ros-${ROS_DISTRO}-nav2-amcl \
    # Map Server
    ros-${ROS_DISTRO}-nav2-map-server \
    # Waypoint следование
    ros-${ROS_DISTRO}-nav2-waypoint-follower \
    # Утилиты
    ros-${ROS_DISTRO}-nav2-util \
    ros-${ROS_DISTRO}-nav2-msgs \
    # Behavior Tree плагины (в lyrical пакет переименован из behaviortree-cpp-v3)
    ros-${ROS_DISTRO}-behaviortree-cpp \
    python3-dev \
    python3-yaml \
    # Сборка своих плагинов против apt Nav2 (rob_box_nav2_plugins, #6302)
    build-essential \
    cmake \
    ros-${ROS_DISTRO}-ament-cmake \
    # Дополнительные зависимости
    ros-${ROS_DISTRO}-navigation2 \
    && rm -rf /var/lib/apt/lists/*

# Nav2 1.1.20 pin from develop does not compile against lyrical Nav2 1.5.2
# (packages.ros.org resolute, 2026-11-18). The humble patches stay in-tree;
# they are not applied on this distro. Porting them is a separate task.
# #4475: узел дерева WouldSpinOnStall. Угол считает rob_box_teleop.turn_in_place
# (том compose, PYTHONPATH в start_nav2_direct.sh) — тот файл, что проверяет pytest.
# doTransform<PoseStamped> в tf2_geometry_msgs.hpp зовёт KDL. Без -lorocos-kdl
# dlopen падает на KDL::Rotation::Quaternion, хотя getTimestamp уже свой.
# В том же .so узел TurnSpin (разворот на угол с доски): клиент действия Spin —
# rclcpp_action и типы nav2_msgs / action_msgs.
# Nav2 1.5 uses C++20 requires and LifecycleNode. Check dlopen with the ROS environment.
COPY would_spin_on_stall.cpp turn_in_place_py.hpp /tmp/turn-bt/
RUN /bin/bash -c "source /opt/ros/${ROS_DISTRO}/setup.bash && cd /tmp/turn-bt && \
    g++ -std=c++20 -fPIC -shared -DBT_PLUGIN_EXPORT \
      -I/opt/ros/${ROS_DISTRO}/include \
      \$(for d in /opt/ros/${ROS_DISTRO}/include/*/; do printf ' -I%s' \"\$d\"; done) \
      -I/tmp/turn-bt -I/usr/include/python3.14 \
      -o /opt/ros/${ROS_DISTRO}/lib/librob_box_would_spin_on_stall_bt_node.so \
      would_spin_on_stall.cpp \
      -L/opt/ros/${ROS_DISTRO}/lib -Wl,-rpath,/opt/ros/${ROS_DISTRO}/lib \
      -Wl,--no-as-needed \
      -lbehaviortree_cpp -lrclcpp -lrclcpp_lifecycle -ltf2 -ltf2_ros -lorocos-kdl -lpython3.14 \
      -lnav_msgs__rosidl_typesupport_cpp -lsensor_msgs__rosidl_typesupport_cpp \
      -lgeometry_msgs__rosidl_typesupport_cpp -ltf2_msgs__rosidl_typesupport_cpp \
      -lrclcpp_action -lnav2_msgs__rosidl_typesupport_cpp -laction_msgs__rosidl_typesupport_cpp" \
    && rm -rf /tmp/turn-bt
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && python3 -c 'import ctypes; ctypes.CDLL("librob_box_would_spin_on_stall_bt_node.so")'
# #6302: признак «упёрся» (#5003, #5512, #5551) — плагин штатного интерфейса nav2_core::ProgressChecker, а не
# патч nav2_controller: собирается против apt Nav2 этого образа и ставится в /opt/ros рядом с ним (индекс ament —
# pluginlib находит его без своего setup.bash), пересборки Nav2 нет. Включается вложением в штатный
# nav2_controller::CompositeProgressChecker — оверлей docker/main/config/nav2/progress_checker_stuck_against.yaml.
# Мерило — scripts/nav2/controller_image_check (8 сцен).
COPY rob_box_nav2_plugins /tmp/rob-box-nav2-plugins/rob_box_nav2_plugins
RUN /bin/bash -c "source /opt/ros/${ROS_DISTRO}/setup.bash \
    && cmake -S /tmp/rob-box-nav2-plugins/rob_box_nav2_plugins -B /tmp/rob-box-nav2-plugins/build \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/ros/${ROS_DISTRO} -DBUILD_TESTING=OFF \
    && cmake --build /tmp/rob-box-nav2-plugins/build -j \$(nproc) \
    && cmake --install /tmp/rob-box-nav2-plugins/build" \
    && rm -rf /tmp/rob-box-nav2-plugins
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && deps=$(LC_ALL=C ldd -r /opt/ros/${ROS_DISTRO}/lib/libstuck_against_progress_checker.so 2>&1) \
    && if echo "$deps" | grep -Eq 'not found|undefined symbol:'; then echo "$deps"; exit 1; fi \
    && python3 -c "import sys; from ament_index_python import get_resources; sys.exit('rob_box_nav2_plugins' not in get_resources('nav2_core__pluginlib__plugin'))" \
    || { echo "FAIL: rob_box_nav2_plugins is not a loadable nav2_core plugin package in the image (#6302)" >&2; exit 1; }
RUN rm -f /etc/apt/apt.conf.d/02proxy

# Создание рабочих директорий
RUN mkdir -p /maps /config/nav2

WORKDIR /workspace

# Health check. На роботе этот блок перекрыт healthcheck в docker-compose.yaml
# (том ./scripts/nav2 → /scripts), поэтому доезжает только со сборкой образа.
# Числа — healthcheck_budget.py (#5150): Timeout 10s не поднимаем (решение
# Шифу 23.11), Interval 15s, StartPeriod 90s. Старый node-list зеленел при
# мёртвом controller_server (#5043).
HEALTHCHECK --interval=15s --timeout=10s --start-period=90s --retries=3 \
    CMD bash /scripts/healthcheck.sh

# Точка входа - ROS2 setup
ENTRYPOINT ["/bin/bash", "-c", "source /opt/ros/${ROS_DISTRO}/setup.bash && exec \"$@\"", "--"]

CMD ["bash"]
