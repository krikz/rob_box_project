#!/usr/bin/env bash
# Колесо hailort (hailo_platform) под Python образа Lyrical — кросс-компиляцией, без QEMU (#6302).
#
#   scripts/build/hailort_wheel_cross.sh <libhailort.so.4.24.0> <каталог-результата> [образ-базы-arm64]
#
# Hailo выпускает колесо hailort только под cp310–cp312; на Lyrical (Ubuntu 26.04) Python 3.14. Обвязка
# hailo_platform — открытый код (github.com/hailo-ai/hailort, MIT): собираем её из тега той же версии, что
# libhailort и hailort_service на Vision Pi, и линкуем с libhailort.so.4.24.0 из вендор-пака
# (docs/deployment/hailo-vendor-artifacts.md §6). Модуль _pyhailort — 8 файлов pybind11, сборка ≈2 мин.
#
# Как устроено: amd64-контейнер ros:<distro>-ros-base (его Python — та же 3.14, что у образа робота) +
# g++-aarch64-linux-gnu; pyconfig.h для aarch64 берётся из arm64-образа базы (docker create + docker cp,
# без запуска под QEMU). Нужны docker, доступ к GitHub (тег hailort, pybind11 по пину hailort) и к apt.
# Переменные: HAILORT_TAG (v4.24.0), ROS_DISTRO (lyrical), APT_PROXY (пусто), PYTHON_TAG (3.14).
set -euo pipefail

[ $# -ge 2 ] && [ -f "$1" ] || { sed -n '2,14p' "$0"; exit 2; }
LIBHAILORT="$(cd "$(dirname "$1")" && pwd)/$(basename "$1")"
OUT="$(mkdir -p "$2" && cd "$2" && pwd)"
BASE_ARM64="${3:-ghcr.io/krikz/rob_box_base:ros2-zenoh-lyrical}"
HAILORT_TAG="${HAILORT_TAG:-v4.24.0}"
ROS_DISTRO="${ROS_DISTRO:-lyrical}"
PYTHON_TAG="${PYTHON_TAG:-3.14}"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

git clone -q --depth 1 --branch "$HAILORT_TAG" https://github.com/hailo-ai/hailort.git "$WORK/hailort"
cp "$LIBHAILORT" "$WORK/libhailort.so.4.24.0"

# pyconfig.h aarch64 из arm64-базы — без запуска контейнера (QEMU не нужен).
cid="$(docker create --platform linux/arm64 "$BASE_ARM64" true)"
docker cp "$cid:/usr/include/aarch64-linux-gnu/python${PYTHON_TAG}/pyconfig.h" "$WORK/pyconfig-aarch64.h"
docker rm "$cid" >/dev/null

cat > "$WORK/build.sh" <<EOF
set -euxo pipefail
if [ -n "${APT_PROXY:-}" ]; then echo 'Acquire::http::Proxy "${APT_PROXY:-}";' > /etc/apt/apt.conf.d/02proxy; fi
apt-get update -qq
DEBIAN_FRONTEND=noninteractive apt-get install -y -qq --no-install-recommends g++-aarch64-linux-gnu python3-wheel python3-setuptools file >/dev/null
mkdir -p /usr/include/aarch64-linux-gnu/python${PYTHON_TAG}
cp /work/pyconfig-aarch64.h /usr/include/aarch64-linux-gnu/python${PYTHON_TAG}/pyconfig.h
printf '%s\n' 'set(CMAKE_SYSTEM_NAME Linux)' 'set(CMAKE_SYSTEM_PROCESSOR aarch64)' \
  'set(CMAKE_C_COMPILER aarch64-linux-gnu-gcc)' 'set(CMAKE_CXX_COMPILER aarch64-linux-gnu-g++)' \
  'set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)' > /tmp/aarch64.cmake
cd /work/hailort/hailort/libhailort/bindings/python/platform
CMAKE_TOOLCHAIN_FILE=/tmp/aarch64.cmake LIBHAILORT_PATH=/work/libhailort.so.4.24.0 \
HAILORT_INCLUDE_DIR=/work/hailort/hailort/libhailort/include PYTHON_EXECUTABLE=/usr/bin/python3 \
PYTHON_INCLUDE_DIRS=/usr/include/python${PYTHON_TAG} CMAKE_BUILD_PARALLEL_LEVEL=2 \
  python3 setup.py bdist_wheel --plat-name linux_aarch64
file build/_pyhailort*.so | grep -q 'ARM aarch64'
cp dist/*.whl /out/
EOF

docker run --rm --cpus 2 -v "$WORK:/work" -v "$OUT:/out" "ros:${ROS_DISTRO}-ros-base" bash /work/build.sh
ls -la "$OUT"/hailort-*.whl
sha256sum "$OUT"/hailort-*.whl
