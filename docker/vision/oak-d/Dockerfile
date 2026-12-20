# OAK-D Camera - использует специализированный базовый образ depthai
# Базовый образ собран из исходников (depthai-core + depthai-ros на Lyrical),
# уже содержит rmw-zenoh, image-transport, opencv, depthai.
# Локальная сборка: docker build --build-arg BASE_IMAGE=rob_box_base:depthai-lyrical
ARG BASE_IMAGE=ghcr.io/krikz/rob_box_base:depthai-lyrical
FROM ${BASE_IMAGE}

# Все необходимые зависимости (rmw-zenoh, image-transport, opencv, depthai) 
# уже установлены в базовом образе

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

# Установка AprilTag пакетов для интеграции детекции в OAK-D контейнер
# Это позволяет избежать отдельного контейнера и снизить нагрузку на Vision Pi
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get dist-upgrade -y && apt-get install -y \
    ros-lyrical-apriltag-ros \
    ros-lyrical-image-transport-plugins \
    ros-lyrical-cv-bridge \
    && rm -rf /var/lib/apt/lists/* 
RUN rm -f /etc/apt/apt.conf.d/02proxy

# Сторож старта (#6302). start_oak_d.sh запускает `ros2 launch /config/oak-d/launch/oakd_with_apriltag.launch.py`;
# файл запуска в образ не копируется — его монтирует compose из docker/vision/config/oak-d. Здесь тот же файл
# подключается из контекста сборки (docker/vision) только на время этой команды и читается тем `ros2`, которым пойдёт
# старт: файл или его импорт, которых этот интерпретатор не видит, роняют сборку, а не контейнер на плате.
# --show-args узлы не запускает. Дальше — что всё из файла запуска установлено: контейнер компонентов
# (`rclcpp_components component_container`), компонент драйвера depthai-ros v3 `depthai_ros_driver::Driver` в индексе
# компонентов (`ros2 component types`; исполняемый `driver` не годится — pluginlib не находит в нём pipeline_gen::RGBD,
# испытание 20.12.2026) и детектор `apriltag_node`.
RUN --mount=type=bind,source=config/oak-d/launch,target=/config/oak-d/launch \
    . /opt/ros/lyrical/setup.sh && \
    ros2 launch /config/oak-d/launch/oakd_with_apriltag.launch.py --show-args >/dev/null && \
    ros2 pkg executables rclcpp_components | grep -qx 'rclcpp_components component_container' && \
    ros2 component types | grep -qx '  depthai_ros_driver::Driver' && \
    ros2 pkg executables apriltag_ros | grep -qx 'apriltag_ros apriltag_node'

# ВАЖНО: Launch файлы и скрипты НЕ копируются в образ!
# Они монтируются через volumes в docker-compose.yaml:
# - ./config:/config:ro (общие конфиги: zenoh, cyclonedds)
# - ./config/oak-d:/config/oak-d:ro (конфиги и launch файлы oak-d)
# - ./scripts/oak-d:/scripts:ro (скрипт запуска)

# CMD монтируется из volume: /scripts/start_oak_d.sh
CMD ["/scripts/start_oak_d.sh"]
