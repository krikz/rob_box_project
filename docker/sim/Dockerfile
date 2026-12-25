# Dockerfile симуляции РОББОКСА: Gazebo Jetty + ros_gz + gz_ros2_control
# и боевой стек навигации Main Pi (amd64).
#
# План: docs/research/2026-11-04-gazebo-sim-navigation.md §6.
#   Шаг 1 — робот в Gazebo едет от /cmd_vel.
#   Шаг 2 — один образ на все сервисы docker/sim/compose.yaml:
#           robot_state_publisher, twist_mux, rtabmap, Nav2 запускаются
#           БОЕВЫМИ скриптами docker/main/scripts/** с БОЕВЫМИ конфигами
#           docker/main/config/** (оба монтируются compose, в образ не копируются).
#
# Сборка из корня репо:
#   docker build -f docker/sim/Dockerfile -t rob_box_sim:local .
# Пересобирать после правки Nav2 робота (docker/main/nav2/: плагин дерева, патчи, шаги их сборки): nav2 в симе с
# образом, собранным из других исходников, не стартует и говорит об этом (docker/sim/nav2_plugin_fresh.sh, #5484, #4560).
#
# Отличия от образов робота (arm64, ghcr.io/krikz/rob_box_base:*):
#   * rtabmap — бинарь ros-lyrical-rtabmap-ros из репозитория ROS (0.23.14), а не
#     introlab3it/rtabmap_ros:lyrical-latest (0.25.2, docker/base/Dockerfile.rtabmap); ядро, как и на роботе,
#     пересобрано с libpointmatcher (слой после Nav2);
#   * rmw_zenoh_cpp — пакет Lyrical из ROS APT.
FROM ros:lyrical-ros-base

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# packages.ros.org на этой машине отдал deb того же размера с чужим SHA256
# (gz-msgs-vendor, gz-ogre-next-vendor, gz-gui-vendor, ros-gz-sim-demos,
# сборка 17.11, exit 100). Прямой curl с хоста тот же URL отдал ожидаемый
# SHA256. Без ретрая apt падает на первом Hash Sum mismatch.
# Pipeline-Depth 0 — тот же приём, что в docker/base/Dockerfile.ros2-zenoh.
RUN printf '%s\n' \
        'Acquire::Retries "5";' \
        'Acquire::http::Pipeline-Depth "0";' \
        > /etc/apt/apt.conf.d/99retries

# Gazebo Jetty + ros2_control (шаг 1). robot_state_publisher и xacro нужны
# боевому скрипту start_robot_state_publisher.sh (сервис robot-state-publisher).
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-lyrical-ros-gz \
        ros-lyrical-gz-ros2-control \
        ros-lyrical-ros2-controllers \
        ros-lyrical-ros2controlcli \
        ros-lyrical-controller-manager \
        ros-lyrical-robot-state-publisher \
        ros-lyrical-xacro \
        python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

# Стек навигации Main Pi: тот же набор, что docker/main/nav2/Dockerfile,
# плюс rtabmap и twist_mux. procps — для healthcheck (pgrep) из боевого compose.
# rmw_zenoh_cpp — из apt дистрибутива, как docker/base/Dockerfile.ros2-zenoh.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-lyrical-navigation2 \
        ros-lyrical-nav2-bringup \
        ros-lyrical-nav2-smac-planner \
        ros-lyrical-nav2-regulated-pure-pursuit-controller \
        ros-lyrical-nav2-simple-commander \
        ros-lyrical-rtabmap-ros \
        ros-lyrical-twist-mux \
        ros-lyrical-behaviortree-cpp \
        ros-lyrical-rmw-zenoh-cpp \
        procps \
        curl \
        ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# ffmpeg — склейка кадров камер-сенсоров в mp4/gif (docker/sim/record_video.sh).
RUN apt-get update && apt-get install -y --no-install-recommends ffmpeg     && rm -rf /var/lib/apt/lists/*

# apriltag_ros — тот же apriltag_node, что в контейнере oak-d робота (стенд локализации #4346:
# тег в мире, детекции в /detections → rtabmap). Отдельный слой: кэш слоёв выше не сбрасывается.
RUN apt-get update && apt-get install -y --no-install-recommends ros-lyrical-apriltag-ros \
    && rm -rf /var/lib/apt/lists/*

# twist_stamper — как в образе twist-mux робота (docker/main/twist_mux/Dockerfile): штамп времени на выходе mux,
# diff_drive_controller Lyrical принимает только TwistStamped (#6302). Отдельный слой: кэш слоёв выше не сбрасывается.
RUN apt-get update && apt-get install -y --no-install-recommends ros-lyrical-twist-stamper \
    && rm -rf /var/lib/apt/lists/*

# Одна синхронизация ROS на весь образ (#6302). Ядро в ros:lyrical-ros-base собрано раньше пакетов, поставленных
# слоями выше (сборка 19.12.2026: rcl/rclcpp/rosidl от 06.06, controller_manager/gz_ros2_control от 16.12), а
# разные синхронизации расходятся в ABI: spawner падал на «undefined symbol
# has_buffer_fields_service_msgs__msg__ServiceEventInfo», gz_ros2_control — SIGSEGV в Configure. Слой стоит после
# всех установок: и со старым кэшем слоёв выше весь образ приходит к одной синхронизации до сборки своих пакетов.
RUN apt-get update \
    && DEBIAN_FRONTEND=noninteractive apt-get dist-upgrade -y --no-install-recommends \
    && rm -rf /var/lib/apt/lists/*
# Проверка ABI тем же путём, что упал: клиент сервиса controller_manager грузит typesupport его сообщений.
RUN . /opt/ros/lyrical/setup.sh && python3 -c "import rclpy; \
from controller_manager_msgs.srv import ListControllers; \
rclpy.init(); node = rclpy.create_node('abi_check'); \
node.create_client(ListControllers, '/abi_check/list_controllers'); \
node.destroy_node(); rclpy.shutdown(); print('controller_manager_msgs typesupport ok')"

# Nav2 — с патчами робота (#4560, #6302). Пакеты выше — Nav2 1.5.4 как в apt, а образ робота пересобирает из исходников
# со своими патчами контроллер, NavFn и слои карты: до этого слоя чистый сим ездил не тем Nav2, что робот. Копии шагов
# нет: robot_nav2_patches.py читает docker/main/nav2/Dockerfile и выполняет шаги патчей отсюда. В образе остаётся
# отметка — sha256 патчей и шагов; её сверяет с чекаутом docker/sim/nav2_plugin_fresh.sh перед стартом nav2.
# Место слоя: после dist-upgrade (библиотеки ложатся на ту версию Nav2, что останется в образе).
COPY docker/main/nav2/Dockerfile docker/main/nav2/*.patch /tmp/robot-nav2/
COPY docker/sim/robot_nav2_patches.py /tmp/robot_nav2_patches.py
RUN python3 /tmp/robot_nav2_patches.py build /tmp/robot-nav2 --mark /opt/rob_box/nav2_patches.sha256 \
    && rm -rf /tmp/robot-nav2 /tmp/robot_nav2_patches.py

ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp

# #4475: WouldSpinOnStall — тот же .so, что docker/main/nav2/Dockerfile.
# bt_navigator грузит rob_box_would_spin_on_stall_bt_node из plugin_lib_names
# (боевой nav2_params.yaml). Без .so configure падает: cannot open shared object.
# Угол считает rob_box_teleop.turn_in_place (том compose, PYTHONPATH в start_nav2_direct.sh).
# doTransform<PoseStamped> зовёт KDL — без -lorocos-kdl dlopen падает на Quaternion.
# ros:lyrical-ros-base — Ubuntu 26.04, Python 3.14 (заголовки уже в базе).
# python3.12 в resolute нет (сборка 18.11: libpython3.12-dev not found,
# -I/usr/include/python3.12 → Python.h: No such file).
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        patch \
        python3-dev \
    && rm -rf /var/lib/apt/lists/*

# Лидар Gazebo Jetty (gz-rendering 10.1.0, ros-lyrical-gz-rendering-vendor 0.4.5) возвращает ложное препятствие на
# ребре кубокарты Ogre2 — тот же дефект, что у Fortress 6.6.4 (#5003, #5248): у семи текстур второго прохода
# GpuRaysScan2nd нет tex_address_mode clamp. Патч тот же, что на Humble (правка из gazebosim/gz-rendering#1319);
# на файл Jetty он ложится без нечёткости, со смещением 61 строка. Путь материала другой — поэтому при переносе
# на Jetty шаг выпал, и до 19.12.2026 сим Lyrical ездил с призрачными точками (#6302).
# Сим 19.12.2026, мир turn90: без патча на карте rtabmap точки за стенами, 14–15 восстановлений, цель сорвана или
# взята за 71.7 с; с патчем — 49.0 с без восстановлений (Humble на Fortress с патчем: 49.5 с без восстановлений).
# Проверка в конце шага: зажим стоит у всех семи текстур — иначе сборка падает, а не молчит.
COPY docker/sim/gpu_lidar_clamp.patch /tmp/gpu_lidar_clamp.patch
RUN material=/opt/ros/lyrical/opt/gz_rendering_vendor/share/gz/gz-rendering/ogre2/media/materials/scripts/gpu_rays.material \
    && lidar_patch=/tmp/gpu_lidar_clamp.patch \
    && if ! patch --dry-run --reverse --forward --batch --fuzz=0 "$material" "$lidar_patch" >/dev/null; then \
        patch --forward --batch --fuzz=0 "$material" "$lidar_patch"; \
    fi \
    && test "$(sed -n '/^material GpuRaysScan2nd/,/^}/p' "$material" | grep -c 'tex_address_mode clamp')" -eq 7 \
    && rm -f "$lidar_patch"

# #5484: дерево поведения приходит из чекаута (том /config), плагин — из образа. Образ старше дерева —
# bt_navigator не загружает дерево с узлом, которого в плагине нет, и молча не активируется. Поэтому рядом с .so
# лежит отметка: sha256 исходников, из которых он собран. Её сверяет docker/sim/nav2_plugin_fresh.sh перед
# стартом nav2 в симе. Список файлов в отметке — тот же, что в COPY (tests/unit/docker/test_sim_nav2_plugin_fresh.py).
# Nav2 1.5 uses C++20 requires and LifecycleNode. Check dlopen with the ROS environment.
COPY docker/main/nav2/would_spin_on_stall.cpp docker/main/nav2/turn_in_place_py.hpp /tmp/turn-bt/
RUN mkdir -p /opt/rob_box && cd /tmp/turn-bt \
    && sha256sum would_spin_on_stall.cpp turn_in_place_py.hpp > /opt/rob_box/nav2_bt_plugin.sha256
RUN /bin/bash -c "source /opt/ros/lyrical/setup.bash && cd /tmp/turn-bt && \
    g++ -std=c++20 -fPIC -shared -DBT_PLUGIN_EXPORT \
      -I/opt/ros/lyrical/include \
      \$(for d in /opt/ros/lyrical/include/*/; do printf ' -I%s' \"\$d\"; done) \
      -I/tmp/turn-bt -I/usr/include/python3.14 \
      -o /opt/ros/lyrical/lib/librob_box_would_spin_on_stall_bt_node.so \
      would_spin_on_stall.cpp \
      -L/opt/ros/lyrical/lib -Wl,-rpath,/opt/ros/lyrical/lib \
      -Wl,--no-as-needed \
      -lbehaviortree_cpp -lrclcpp -lrclcpp_lifecycle -ltf2 -ltf2_ros -lorocos-kdl -lpython3.14 \
      -lnav_msgs__rosidl_typesupport_cpp -lsensor_msgs__rosidl_typesupport_cpp \
      -lgeometry_msgs__rosidl_typesupport_cpp -ltf2_msgs__rosidl_typesupport_cpp \
      -lrclcpp_action -lnav2_msgs__rosidl_typesupport_cpp -laction_msgs__rosidl_typesupport_cpp" \
    && rm -rf /tmp/turn-bt
RUN . /opt/ros/lyrical/setup.sh && python3 -c 'import ctypes; ctypes.CDLL("librob_box_would_spin_on_stall_bt_node.so")'

# ICP одометрии — через libpointmatcher, как на роботе (docker/base/Dockerfile.rtabmap, #6302): ros-lyrical-rtabmap
# собран без него (в Lyrical libpointmatcher не выпущен), и умолчания ICP другие — PCL, PointToPlane=false,
# MaxCorrespondenceDistance 0,05. Тот же скрипт пересобирает ядро 0.23.14 из тега, с которого выпущен пакет, и меняет
# только librtabmap_core и Version.h; rtabmap_ros из apt остаётся. RealSense2 выключен: в пакете его нет, а
# librealsense2 в образе есть — без флага Version.h разошёлся бы с пакетным, и скрипт остановил бы сборку.
# Слой после Nav2: кеш слоёв выше не сбрасывается. Пакет rtabmap в apt обновился — тег и sha256 ниже тоже
# (заголовки и версия сверяются, сборка встанет).
COPY docker/base/rtabmap/rtabmap_pointmatcher.sh /tmp/rtabmap_pointmatcher.sh
RUN apt-get update && apt-get install -y --no-install-recommends \
        libboost-thread-dev \
        libboost-program-options-dev \
        libboost-date-time-dev \
        libboost-chrono-dev \
        libyaml-cpp-dev \
        libeigen3-dev \
        cmake \
    && rm -rf /var/lib/apt/lists/* \
    && JOBS=8 bash /tmp/rtabmap_pointmatcher.sh deps
# Правки ядра — те же, что у робота (docker/base/rtabmap/patches, #6302): ложатся и на 0.23.14-lyrical.
COPY docker/base/rtabmap/patches /tmp/rtabmap_patches
ARG RTABMAP_CORE_REF=0.23.14-lyrical
ARG RTABMAP_CORE_SHA256=c7f44d93672877f61bafd374a816467fa1d35db6126b549da4d4ca268c0f673e
RUN apt-get update && apt-get install -y --no-install-recommends patch && rm -rf /var/lib/apt/lists/* \
    && RTABMAP_PREFIX=/opt/ros/lyrical RTABMAP_REF="$RTABMAP_CORE_REF" RTABMAP_SHA256="$RTABMAP_CORE_SHA256" \
        RTABMAP_CMAKE_ARGS="-DWITH_REALSENSE2=OFF" JOBS=8 bash /tmp/rtabmap_pointmatcher.sh core \
    && rm -rf /tmp/rtabmap_pointmatcher.sh /tmp/rtabmap_patches

# Сообщения узла слоя карты (#4369). Сам узел стенд берёт из чекаута (compose.map_layer.yaml), а типы сообщений
# собираются: без них узел падает на импорте. Правка .srv или .msg — повод пересобрать образ.
WORKDIR /ws
COPY src/rob_box_perception_msgs /ws/src/rob_box_perception_msgs
RUN source /opt/ros/lyrical/setup.bash \
    && colcon build --packages-select rob_box_perception_msgs \
    && rm -rf /ws/build /ws/log

# Исходники сима — последними: их правят чаще всего, а Nav2 и rtabmap выше тогда берутся из кеша.
COPY src/rob_box_description /ws/src/rob_box_description
# Облака дальномеров сим и робот считают одним модулем: rob_box_nav_common.tof_zones (#6972).
COPY src/rob_box_nav_common /ws/src/rob_box_nav_common
COPY src/rob_box_sim /ws/src/rob_box_sim
RUN source /opt/ros/lyrical/setup.bash \
    && colcon build --packages-select rob_box_description rob_box_nav_common rob_box_sim \
    && rm -rf /ws/build /ws/log

COPY docker/sim/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "rob_box_sim", "sim.launch.py"]
