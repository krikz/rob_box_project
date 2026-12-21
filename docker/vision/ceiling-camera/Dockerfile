# Ceiling Camera - использует базовый образ ros2-zenoh
# Локальная сборка: docker build --build-arg BASE_IMAGE=rob_box_base:ros2-zenoh
ARG BASE_IMAGE=ghcr.io/krikz/rob_box_base:ros2-zenoh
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

# USB Camera — контракт develop: ros2 run usb_cam usb_cam_node_exe
# (start_ceiling_camera.sh, camera_params.yaml). Бинарного ros-lyrical-usb-cam
# в packages.ros.org нет (resolute amd64/arm64, 2026-11-17: в pool только
# orig.tar.gz + .dsc + debian.tar.xz, в Packages.gz пакета нет). v4l2_camera
# есть, но это другой узел и другие параметры — контракт не подменяем.
# Собираем выпущенный usb_cam 0.8.1 из того же source-пакета.
# apriltag-ros — детектор тегов потолка (ceiling_apriltag.launch.py), запускается
# только при CEILING_APRILTAG_ENABLED=true; python3-numpy — кормушка ceiling_tag_feed.py.
ARG USB_CAM_VERSION=0.8.1
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get dist-upgrade -y && apt-get install -y \
    ros-lyrical-image-transport-plugins \
    ros-lyrical-cv-bridge \
    ros-lyrical-apriltag-ros \
    ros-lyrical-camera-info-manager \
    ros-lyrical-image-transport \
    ros-lyrical-ament-cmake-auto \
    ros-lyrical-rosidl-default-generators \
    python3-numpy \
    python3-colcon-common-extensions \
    build-essential \
    cmake \
    curl \
    ca-certificates \
    ffmpeg \
    libavcodec-dev \
    libavformat-dev \
    libavutil-dev \
    libswscale-dev \
    v4l-utils \
    && rm -rf /var/lib/apt/lists/*
# Распаковка — Python tarfile, не GNU tar: tar 1.35 из Resolute под QEMU user-mode (сборка ARM64 на katana,
# qemu-user-static 6.2) падает на вложенных файлах «Cannot open/mkdir: Function not implemented» — новый
# системный вызов QEMU не знает (прогон 50548577060, 19.12; воспроизводится и в Docker Desktop). tarfile ходит
# обычными openat/mkdirat; filter='data' не пускает пути за пределы каталога.
RUN set -eux; \
    pool="http://packages.ros.org/ros2/ubuntu/pool/main/r/ros-lyrical-usb-cam"; \
    mkdir -p /tmp/usb_cam_src; \
    curl -fsSL -o /tmp/usb_cam_src/usb_cam.orig.tar.gz \
        "${pool}/ros-lyrical-usb-cam_${USB_CAM_VERSION}.orig.tar.gz"; \
    python3 -c "import tarfile, sys; tarfile.open(sys.argv[1]).extractall(sys.argv[2], filter='data')" \
        /tmp/usb_cam_src/usb_cam.orig.tar.gz /tmp/usb_cam_src; \
    src="$(echo /tmp/usb_cam_src/ros-lyrical-usb-cam-*)"; \
    test -f "${src}/package.xml"; \
    mkdir -p /ws/src; \
    mv "${src}" /ws/src/usb_cam; \
    rm -rf /tmp/usb_cam_src
# Выпущенный 0.8.1 (orig.tar.gz от 2026-04-29) не собирается на lyrical.
# FFmpeg 8 (Ubuntu 26.04): avcodec_close и AV_PIX_FMT_XVMC удалены — те же
# правки, что upstream 41805f7 и 1d1970b (main их уже имеет, релиз 0.8.1 нет).
# image_transport / camera_info_manager lyrical помечают старые перегрузки
# deprecated, а CMake пакета включает -Werror: те же две замены, что открытый
# ros-drivers/usb_cam#393 (main на 2026-11-17 их ещё не влил). package.xml
# остаётся 0.8.1, узел — usb_cam_node_exe. Патчи inline: .dockerignore режет контекст.
RUN set -eux; \
    python3 - << 'PY'
from pathlib import Path
root = Path("/ws/src/usb_cam")

def replace_once(path, old, new, label):
    text = path.read_text()
    count = text.count(old)
    if count != 1:
        raise SystemExit(f"{label}: expected 1 match in {path}, found {count}")
    path.write_text(text.replace(old, new, 1))

replace_once(
    root / "include/usb_cam/formats/mjpeg.hpp",
    "    if (m_avcodec_context) {\n      avcodec_close(m_avcodec_context);\n      avcodec_free_context(&m_avcodec_context);\n    }\n",
    "    if (m_avcodec_context) {\n      avcodec_free_context(&m_avcodec_context);\n    }\n",
    "avcodec_close",
)
replace_once(
    root / "include/usb_cam/formats/av_pixel_format_helper.hpp",
    "\n\n"
    "  {stringify(AV_PIX_FMT_XVMC), AV_PIX_FMT_XVMC},                      ///< XVideo Motion\n"
    "                                                                      ///< Acceleration via common\n"
    "                                                                      ///< packet passing\n"
    "\n\n",
    "\n\n",
    "AV_PIX_FMT_XVMC",
)
# Путь src/ros2/: в main файл переехал в src/, hunkи те же.
replace_once(
    root / "src/ros2/usb_cam_node.cpp",
    "      image_transport::create_camera_publisher(this, BASE_TOPIC_NAME,\n"
    "      rclcpp::QoS {100}.get_rmw_qos_profile()))),",
    "      image_transport::create_camera_publisher(\n"
    "        *this, BASE_TOPIC_NAME, rclcpp::QoS {100}))),",
    "create_camera_publisher",
)
replace_once(
    root / "src/ros2/usb_cam_node.cpp",
    "    new camera_info_manager::CameraInfoManager(\n"
    "      this, m_parameters.camera_name, m_parameters.camera_info_url));",
    "    new camera_info_manager::CameraInfoManager(\n"
    "      this->get_node_base_interface(),\n"
    "      this->get_node_services_interface(),\n"
    "      this->get_node_logging_interface(),\n"
    "      m_parameters.camera_name,\n"
    "      m_parameters.camera_info_url,\n"
    "      rclcpp::QoS(100)));",
    "CameraInfoManager",
)
PY
# Штамп кадра (#6751). Выпуск 0.8.1 в get_epoch_time_shift_us() делит микросекунды на 1000, и штамп уходит в
# прошлое на дробную часть секунды, которая была на часах при старте узла (робот, 21.12.2026: кадры на 0,65 с
# раньше колёсной одометрии; в main upstream эта строка уже исправлена). Сам сдвиг «монотонные часы → время
# суток» выпуск считает один раз в конструкторе. Vision без RTC: chrony двигает её часы шагом уже после загрузки
# (21.12 — на 3705 с через три минуты), и узел, стартовавший раньше шага, метил бы кадры старым временем до
# перезапуска. Поэтому сдвиг берётся заново на каждом кадре: это два чтения часов на 15 кадров в секунду.
# Блок отдельный и с меткой usb-cam-stamp: его исполняет tests/unit/docker/test_ceiling_camera_stamp.py.
RUN set -eux; \
    python3 - << 'PY'
# usb-cam-stamp
from pathlib import Path
root = Path("/ws/src/usb_cam")

def replace_exactly(path, old, new, label, expected):
    text = path.read_text()
    count = text.count(old)
    if count != expected:
        raise SystemExit(f"{label}: expected {expected} matches in {path}, found {count}")
    path.write_text(text.replace(old, new))

replace_exactly(
    root / "include/usb_cam/utils.hpp",
    "epoch_time.tv_sec * 1000000 + epoch_time.tv_usec / 1000.0;",
    "epoch_time.tv_sec * 1000000 + epoch_time.tv_usec;",
    "epoch_us",
    1,
)
# Два места: чтение кадра через mmap и через userptr.
replace_exactly(
    root / "src/usb_cam.cpp",
    "calc_img_timestamp(buf.timestamp, m_epoch_time_shift_us);",
    "calc_img_timestamp(\n        buf.timestamp, usb_cam::utils::get_epoch_time_shift_us());",
    "calc_img_timestamp",
    2,
)
PY
# set +u только на source: setup.bash читает AMENT_TRACE_SETUP_FILES без
# дефолта и падает под nounset (тот же приём, что docker/ci/Dockerfile).
RUN bash -c "set -eux; set +u; source /opt/ros/lyrical/setup.bash; set -u; \
    cd /ws; \
    colcon build --merge-install --packages-select usb_cam \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF; \
    test -x /ws/install/lib/usb_cam/usb_cam_node_exe"

# Сторож старта (#6302). start_ceiling_camera.sh при CEILING_APRILTAG_ENABLED=true запускает в фоне
# `ros2 launch /config/ceiling-camera/launch/ceiling_apriltag.launch.py`; файл запуска в образ не копируется — его
# монтирует compose из docker/vision/config/ceiling-camera. Здесь тот же файл подключается из контекста сборки
# (docker/vision) только на время этой команды и читается тем `ros2`, которым пойдёт старт. --show-args узлы не
# запускает. `ros2 pkg executables` — что детектор тегов из файла запуска и узел камеры (`exec ros2 run`) установлены.
RUN --mount=type=bind,source=config/ceiling-camera/launch,target=/config/ceiling-camera/launch \
    bash -c "set -eu; set +u; source /opt/ros/lyrical/setup.bash; source /ws/install/setup.bash; set -u; \
    ros2 launch /config/ceiling-camera/launch/ceiling_apriltag.launch.py --show-args >/dev/null; \
    ros2 pkg executables apriltag_ros | grep -qx 'apriltag_ros apriltag_node'; \
    ros2 pkg executables usb_cam | grep -qx 'usb_cam usb_cam_node_exe'"

RUN printf '%s\n' "${USB_CAM_VERSION}" > /version.txt
RUN rm -f /etc/apt/apt.conf.d/02proxy

# Создаем директорию для camera_info файлов (требуется для usb_cam)
# Фактический файл калибровки будет монтирован через volume
RUN mkdir -p /root/.ros/camera_info

# ВАЖНО: Скрипты и конфиги НЕ копируются в образ!
# Они монтируются через volumes в docker-compose.yaml:
# - ./config:/config:ro (общие конфиги: zenoh)
# - ./config/ceiling-camera:/config/ceiling-camera:ro (конфиг камеры)
# - ./config/ceiling-camera/ceiling_camera.yaml:/root/.ros/camera_info/ceiling_camera.yaml:ro (калибровка)
# - ./scripts/ceiling-camera:/scripts:ro (скрипт запуска)

# CMD монтируется из volume: /scripts/start_ceiling_camera.sh
CMD ["/scripts/start_ceiling_camera.sh"]
