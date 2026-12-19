# AprilTag Detection - использует базовый образ ros2-zenoh
# Локальная сборка: docker build --build-arg BASE_IMAGE=rob_box_base:ros2-zenoh
ARG BASE_IMAGE=ghcr.io/krikz/rob_box_base:ros2-zenoh
FROM ${BASE_IMAGE}

# Установка AprilTag пакетов
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get dist-upgrade -y && apt-get install -y \
    ros-lyrical-apriltag-ros \
    ros-lyrical-image-transport-plugins \
    ros-lyrical-cv-bridge \
    && rm -rf /var/lib/apt/lists/*

RUN echo $(dpkg -s ros-lyrical-apriltag-ros | grep 'Version' | sed -r 's/Version:\s([0-9]+.[0-9]+.[0-9]+).*/\1/g') > /version.txt

# ВАЖНО: Скрипты и конфиги НЕ копируются в образ!
# Они монтируются через volumes в docker-compose.yaml:
# - ./config:/config:ro (общие конфиги: zenoh, cyclonedds)
# - ./config/apriltag:/config/apriltag:ro (конфиг apriltag)
# - ./scripts/apriltag:/scripts:ro (скрипт запуска)

# CMD монтируется из volume: /scripts/start_apriltag.sh
CMD ["/scripts/start_apriltag.sh"]
