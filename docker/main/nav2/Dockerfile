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
    # Дополнительные зависимости
    ros-${ROS_DISTRO}-navigation2 \
    && rm -rf /var/lib/apt/lists/*

# Nav2 1.5.4 from source with the robot's patches (#6302). The tag is the version
# of the apt packages above: the rebuilt libraries replace theirs in /opt/ros, so
# a source tag that differs from apt breaks the ABI. dist-upgrade above can move
# apt on; then the build stops until the tag is raised and the patches re-checked.
# - on any controller abort, terminate the pending FollowPath too (#4694): all
#   nine failure branches of computeControl. SimpleActionServer::work() still
#   accepts a pending goal on the same thread after terminate_current() and the
#   BT never sees FAILURE;
# - progress also fails when the base is stuck against an obstacle (#5003), and
#   a turn in place counts as motion (#5512); a turn in place that cannot happen
#   is the same failure (#5551). The decision is C++ in controller_server
#   (ADR-0148), thrown as FailedToMakeProgress;
# - NavFn gradient origin normalization (#4682);
# - the static layer of a rolling costmap kept in the map's own frame (global
#   costmap: map/map) reports only the map's extent, as Nav2 1.1 did (#6302,
#   HIL 22.12). Since 1.5 (upstream #6064) it reported the whole 120 x 120 m window
#   on every update: planner_server repainted and reinflated 5.76 M cells a second
#   under the costmap lock, 22-27 % of a Main Pi core, and is_path_valid timed
#   out behind it (2.5-3.7 times a goal on the turn scenes, each a replan); a
#   40 x 40 m window cost 2.7 % and 0-0.5 time-outs. Another frame keeps the
#   upstream full-window bounds;
# - clear_entirely publishes the cleared costmap at once (#5101);
# - recovery BackUp skips a collision tick when the local costmap_raw copy is
#   older than costmap_freshness_tolerance; past the skip limit it fails closed
#   (#5003). behavior_server keeps the copy's stamp itself: a member in
#   CostmapSubscriber would change a layout stock Nav2 binaries share.
# nav2_common (the nav2_package() CMake macro) is a build tool: the runtime image has no apt package of it, so
# colcon builds it from the same tag first; nothing of it is copied to /opt/ros.
# NAV2_PATCH_SET chooses what is rebuilt (docs/research/2026-12-20-nav2-1.5.4-patch-bugs.md):
# - light (default): nav2_controller and nav2_navfn_planner with the first three
#   patches, and the costmap layer plugins (liblayers.so) with the fourth — their
#   bugs are in the 1.5.4 code. Leaf libraries: no other Nav2 library links
#   against them (pluginlib loads the layers), so the costmap core and client and
#   nav2_behaviors stay apt;
# - full: also the costmap core and client and nav2_behaviors with the last two patches. The
#   tree waits 1 s between a costmap clear and BackUp (CostmapRefills), so they are
#   needed only if local costmap_raw publication stalls on Main Pi (first trial).
# Not applied here: controller_goal_tf_fail (Nav2 1.5 throws ControllerTFError on
# a failed goal transform), controller_goal_tf_epoch (decided after the
# Humble/Lyrical comparison in the isolated sim, #6302), bond_heartbeat_period
# (bond_heartbeat_period is a parameter in Nav2 1.5, #6353), navfn_refuse_unknown_tail (#4771: on 1.5.4
# NavFn's path never matched the rule — 0 of 1162 sim paths, 0 refusals on the robot in 48 h; the goal behind
# a seen wall is dropped by the goal progress guard instead, #6753).
ARG NAV2_PATCH_SET=light
ARG NAV2_SRC_URL="https://github.com/ros-navigation/navigation2/archive/c98a7dbad3e9b5f196cdc8b6384b3355d311150d.tar.gz"
COPY controller_progress_abort.patch controller_stuck_against.patch \
    navfn_gradient_origin.patch costmap_static_rolling_bounds.patch \
    costmap_publish_on_clear.patch behavior_costmap_freshness.patch /tmp/nav2-patches/
RUN for package in nav2-controller nav2-navfn-planner nav2-costmap-2d \
        $(if [ "${NAV2_PATCH_SET}" = full ]; then echo nav2-behaviors; fi); do \
        version=$(dpkg-query -W -f='${Version}' "ros-${ROS_DISTRO}-${package}") || exit 1; \
        case "$version" in \
            1.5.4-*) ;; \
            *) echo "FAIL: ros-${ROS_DISTRO}-${package} ${version}, patched sources are Nav2 1.5.4 (c98a7dba): raise the tag in NAV2_SRC_URL and re-check the patches (#6302)" >&2; exit 1 ;; \
        esac; \
    done \
    && case "${NAV2_PATCH_SET}" in \
        light|full) ;; \
        *) echo "FAIL: NAV2_PATCH_SET=${NAV2_PATCH_SET}, expected light or full (#6302)" >&2; exit 1 ;; \
    esac \
    && apt-get update && apt-get install -y \
    build-essential \
    curl \
    patch \
    python3-colcon-common-extensions \
    && mkdir -p /tmp/nav2-fix/src \
    && curl -fsSL -o /tmp/nav2-fix/navigation2.tar.gz "${NAV2_SRC_URL}" \
    && tar -xzf /tmp/nav2-fix/navigation2.tar.gz -C /tmp/nav2-fix/src \
    && mv /tmp/nav2-fix/src/navigation2-c98a7dbad3e9b5f196cdc8b6384b3355d311150d /tmp/nav2-fix/src/navigation2 \
    && for patch_file in controller_progress_abort controller_stuck_against \
        navfn_gradient_origin costmap_static_rolling_bounds \
        $(if [ "${NAV2_PATCH_SET}" = full ]; then echo costmap_publish_on_clear behavior_costmap_freshness; fi); do \
         patch -d /tmp/nav2-fix/src/navigation2 -p1 --forward --batch --fuzz=0 \
             <"/tmp/nav2-patches/${patch_file}.patch" || exit 1; \
       done \
    && rm -rf /var/lib/apt/lists/*
RUN /bin/bash -c "source /opt/ros/${ROS_DISTRO}/setup.bash && cd /tmp/nav2-fix && \
    colcon build --base-paths /tmp/nav2-fix/src/navigation2 \
        --packages-select nav2_common nav2_navfn_planner nav2_controller nav2_costmap_2d \
        \$(if [ '${NAV2_PATCH_SET}' = full ]; then echo nav2_behaviors; fi) \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF" \
    && : install-rebuilt-begin \
    && cp /tmp/nav2-fix/install/nav2_controller/lib/libcontroller_server_core.so \
        /opt/ros/${ROS_DISTRO}/lib/libcontroller_server_core.so \
    && cp /tmp/nav2-fix/install/nav2_controller/lib/nav2_controller/controller_server \
        /opt/ros/${ROS_DISTRO}/lib/nav2_controller/controller_server \
    && cp /tmp/nav2-fix/install/nav2_navfn_planner/lib/libnav2_navfn_planner.so \
        /opt/ros/${ROS_DISTRO}/lib/libnav2_navfn_planner.so \
    && cp /tmp/nav2-fix/install/nav2_costmap_2d/lib/liblayers.so \
        /opt/ros/${ROS_DISTRO}/lib/liblayers.so \
    && if [ "${NAV2_PATCH_SET}" = full ]; then \
        cp /tmp/nav2-fix/install/nav2_costmap_2d/lib/libnav2_costmap_2d_core.so \
            /tmp/nav2-fix/install/nav2_costmap_2d/lib/libnav2_costmap_2d_client.so \
            /opt/ros/${ROS_DISTRO}/lib/ \
        && cp /tmp/nav2-fix/install/nav2_behaviors/lib/libbehavior_server_core.so \
            /opt/ros/${ROS_DISTRO}/lib/libbehavior_server_core.so \
        && cp /tmp/nav2-fix/install/nav2_behaviors/lib/nav2_behaviors/behavior_server \
            /opt/ros/${ROS_DISTRO}/lib/nav2_behaviors/behavior_server \
        && cp /tmp/nav2-fix/install/nav2_behaviors/lib/libnav2_spin_behavior.so \
            /tmp/nav2-fix/install/nav2_behaviors/lib/libnav2_wait_behavior.so \
            /tmp/nav2-fix/install/nav2_behaviors/lib/libnav2_assisted_teleop_behavior.so \
            /opt/ros/${ROS_DISTRO}/lib/ \
        && cp /tmp/nav2-fix/install/nav2_behaviors/lib/libnav2_drive_on_heading_behavior.so \
            /opt/ros/${ROS_DISTRO}/lib/libnav2_drive_on_heading_behavior.so \
        && cp /tmp/nav2-fix/install/nav2_behaviors/lib/libnav2_back_up_behavior.so \
            /opt/ros/${ROS_DISTRO}/lib/libnav2_back_up_behavior.so; \
    fi \
    && : install-rebuilt-end \
    && echo "#5003: the shared-library linker allows undefined symbols, so a broken image builds silently. A symbol undefined in a plugin .so is fine when behavior_server defines it; fail only when no .so in the image defines it." \
    && nm -D --defined-only /opt/ros/${ROS_DISTRO}/lib/*.so > /tmp/nav2-defined-symbols \
    && for so in libnav2_back_up_behavior.so libnav2_drive_on_heading_behavior.so libbehavior_server_core.so; do \
         for sym in $(nm -D --undefined-only /opt/ros/${ROS_DISTRO}/lib/$so | awk '/nav2_behaviors|behavior_server/ {print $2}'); do \
           if ! grep -ql " ${sym}$" /tmp/nav2-defined-symbols; then \
             echo "FAIL: ${sym} is undefined in $so and defined by no .so in the image (#5003)" >&2; \
             exit 1; \
           fi; \
         done; \
       done \
    && rm -rf /tmp/nav2-fix /tmp/nav2-patches /tmp/nav2-defined-symbols
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && \
    for server in nav2_controller/controller_server nav2_behaviors/behavior_server; do \
        deps=$(LC_ALL=C ldd -r "/opt/ros/${ROS_DISTRO}/lib/$server" 2>&1) || { echo "$deps"; exit 1; }; \
        echo "$deps"; \
        if echo "$deps" | grep -Eq 'not found|undefined symbol:'; then exit 1; fi; \
        core="lib${server#*/}_core.so"; \
        echo "$deps" | grep -Fq "$core => /opt/ros/${ROS_DISTRO}/lib/$core (" || exit 1; \
    done; \
    for plugin in libnav2_navfn_planner.so liblayers.so libnav2_back_up_behavior.so libnav2_drive_on_heading_behavior.so \
        libnav2_spin_behavior.so libnav2_wait_behavior.so libnav2_assisted_teleop_behavior.so; do \
        python3 -c "import ctypes, sys; ctypes.CDLL('libbehavior_server_core.so', mode=ctypes.RTLD_GLOBAL); ctypes.CDLL(sys.argv[1])" "$plugin" \
            || { echo "FAIL: dlopen $plugin"; exit 1; }; \
    done
# #4475: узел дерева WouldSpinOnStall. Угол считает rob_box_teleop.turn_in_place
# (том compose, PYTHONPATH в start_nav2_direct.sh) — тот файл, что проверяет pytest.
# doTransform<PoseStamped> в tf2_geometry_msgs.hpp зовёт KDL. Без -lorocos-kdl
# dlopen падает на KDL::Rotation::Quaternion, хотя getTimestamp уже свой.
# Разворот на угол с доски — штатный Spin дерева (is_recovery="false"); свой узел TurnSpin снят
# (Nav2 1.5.4 читает spin_dist на каждом старте, опись уборки §12.2).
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
