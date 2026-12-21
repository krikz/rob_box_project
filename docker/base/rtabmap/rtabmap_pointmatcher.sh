#!/usr/bin/env bash
# Пересборка ядра rtabmap с libpointmatcher поверх уже установленного rtabmap (#6302).
#
# Зачем. На Humble ICP одометрии шёл через libpointmatcher (Icp/Strategy=1, PointToPlane, MaxCorrespondenceDistance
# 0,1): introlab брал его из ros-humble-libpointmatcher. В Lyrical libpointmatcher и libnabo не выпущены (в
# rosdistro lyrical/distribution.yaml у них нет version, в package.xml rtabmap 0.23.14 зависимость закомментирована:
# «Not available on lyrical»), и rtabmap в образе introlab и в apt собран без него: ICP через PCL, PointToPlane=false,
# 0,05. Умолчания меняет одна строка Version.h (#define RTABMAP_POINTMATCHER) — наши конфиги их не задают, поэтому
# на Lyrical одометрия молча сменила алгоритм: icp_odometry 65–70 % ядра Pi 5 против 26 % на Humble (доска KEK
# 14:17Z 20.12).
#
# Что делает. Собирает libnabo и libpointmatcher статически (-fPIC) в /usr/local, затем ядро rtabmap ТОЙ ЖЕ версии,
# что установлена, и заменяет только librtabmap_core и его Version.h. ABI для собранных ранее rtabmap_ros тот же:
# сверяется, что новый Version.h отличается от установленного ровно строкой RTABMAP_POINTMATCHER (иначе сборка
# стоит), а члены RegistrationIcp и Parameters от этого флага не зависят.
#
# Запуск: rtabmap_pointmatcher.sh deps|core|all (по умолчанию all). Два шага — два слоя Dockerfile: под qemu
# libpointmatcher собирается ~30 мин, ядро ~45 мин, и сбой сверки ядра не должен выбрасывать собранный libpointmatcher.
#   deps — libnabo и libpointmatcher в /usr/local;
#   core — ядро rtabmap (нужны переменные ниже) поверх установленного.
# Переменные шага core (обязательны, кроме JOBS):
#   RTABMAP_PREFIX      — префикс установленного rtabmap: /usr/local (база introlab) или /opt/ros/lyrical (apt).
#   RTABMAP_REF         — коммит или тег introlab/rtabmap, из которого собран установленный (см. Dockerfile).
#   RTABMAP_SHA256      — sha256 архива codeload.github.com этого коммита/тега.
#   RTABMAP_CMAKE_ARGS  — те же опции cmake, что у установленной сборки (introlab: -DWITH_OPENGV=ON).
#   JOBS                — параллельность make (по умолчанию nproc).
set -euo pipefail

MODE="${1:-all}"
case "$MODE" in
    deps|core|all) ;;
    *) echo "rtabmap_pointmatcher: режим $MODE — ждали deps, core или all" >&2; exit 2 ;;
esac
RTABMAP_CMAKE_ARGS="${RTABMAP_CMAKE_ARGS:-}"
JOBS="${JOBS:-$(nproc)}"

# Версии libnabo и libpointmatcher — последние выпуски (1.1.2 от 2026-11, 1.4.4 от 2024-12); те же ветки 1.1/1.4,
# что у ros-humble-libnabo/-libpointmatcher на Humble.
LIBNABO_VERSION=1.1.2
LIBNABO_SHA256=6910baea4fec3c85814944eb5d06e3b23ede54deef5ffca4504724d8684362d8
LIBPOINTMATCHER_VERSION=1.4.4
LIBPOINTMATCHER_SHA256=87258fce8638979f4a6568895045f363ceb754ae63686f757d4d922b155b2e70

work="$(mktemp -d /tmp/rtabmap-pm.XXXXXX)"
trap 'rm -rf "$work"' EXIT

fetch() {  # fetch <url> <sha256> <каталог>
    local url="$1" sha="$2" dir="$3"
    curl -fsSL --retry 5 --retry-delay 3 -o "$work/src.tar.gz" "$url"
    echo "$sha  $work/src.tar.gz" | sha256sum -c -
    mkdir -p "$dir"
    tar -xzf "$work/src.tar.gz" -C "$dir" --strip-components=1
    rm -f "$work/src.tar.gz"
}

defines() {  # активные #define RTABMAP_* файла Version.h, по одному в строке
    grep -E '^[[:space:]]*#define[[:space:]]+RTABMAP_[A-Z0-9_]+' "$1" | awk '{print $2}' | sort -u
}

build_deps() {
    # ── libnabo (статически, -fPIC: войдёт в librtabmap_core.so) ──────────────────────────────────────────────────────
    fetch "https://codeload.github.com/ethz-asl/libnabo/tar.gz/refs/tags/$LIBNABO_VERSION" "$LIBNABO_SHA256" "$work/libnabo"
    cmake -S "$work/libnabo" -B "$work/build-nabo" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
        -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DSHARED_LIBS=OFF -DLIBNABO_BUILD_DOXYGEN=OFF \
        -DLIBNABO_BUILD_EXAMPLES=OFF -DLIBNABO_BUILD_TESTS=OFF -DLIBNABO_BUILD_PYTHON=OFF
    cmake --build "$work/build-nabo" -j "$JOBS"
    cmake --install "$work/build-nabo"

    # ── libpointmatcher (статически, -fPIC) ──────────────────────────────────────────────────────────────────────────
    fetch "https://codeload.github.com/norlab-ulaval/libpointmatcher/tar.gz/refs/tags/$LIBPOINTMATCHER_VERSION" \
        "$LIBPOINTMATCHER_SHA256" "$work/libpointmatcher"
    # Boost 1.89+ (в Resolute 1.90) не поставляет библиотеку boost_system (она только заголовки с 1.69) — компонент
    # «system» в find_package роняет cmake. Правка точечная; не сработала — сборка стоит.
    # Тот же список — в шаблоне libpointmatcherConfig.cmake, который читает cmake rtabmap.
    sed -i 's/COMPONENTS thread system program_options/COMPONENTS thread program_options/' \
        "$work/libpointmatcher/CMakeLists.txt" "$work/libpointmatcher/libpointmatcherConfig.cmake.in"
    if grep -q 'COMPONENTS thread system' \
            "$work/libpointmatcher/CMakeLists.txt" "$work/libpointmatcher/libpointmatcherConfig.cmake.in"; then
        echo "rtabmap_pointmatcher: правка Boost в libpointmatcher не легла" >&2
        exit 1
    fi
    cmake -S "$work/libpointmatcher" -B "$work/build-pm" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
        -DBUILD_SHARED_LIBS=OFF -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DBUILD_EXAMPLES=OFF -DBUILD_EVALUATIONS=OFF \
        -DBUILD_TESTS=OFF -DBUILD_PYTHON_MODULE=OFF
    cmake --build "$work/build-pm" -j "$JOBS"
    cmake --install "$work/build-pm"

}

build_core() {
    # Окружение ROS: g2o, GTSAM и прочие зависимости ядра лежат в /opt/ros/<дистрибутив>. introlab собирал ядро после
    # `source /ros_entrypoint.sh`; без него cmake их не находит, и Version.h теряет RTABMAP_G2O/GTSAM — сверка ниже
    # останавливает такую сборку (так и было: прогон 50650677434, arm64).
    local ros_setup="/opt/ros/${ROS_DISTRO:-lyrical}/setup.sh"
    if [ -f "$ros_setup" ]; then
        set +u
        # shellcheck disable=SC1090
        . "$ros_setup"
        set -u
    fi
    : "${RTABMAP_PREFIX:?}" "${RTABMAP_REF:?}" "${RTABMAP_SHA256:?}"
    installed_version_h="$(find "$RTABMAP_PREFIX/include" -path '*/rtabmap-*/rtabmap/core/Version.h' | head -n 1)"
    installed_core="$(find "$RTABMAP_PREFIX/lib" -maxdepth 2 -type f -name 'librtabmap_core.so.*.*.*' | head -n 1)"
    test -n "$installed_version_h" && test -n "$installed_core" || {
        echo "rtabmap_pointmatcher: в $RTABMAP_PREFIX нет установленного rtabmap (Version.h, librtabmap_core.so.X.Y.Z)" >&2
        exit 1
    }
    if defines "$installed_version_h" | grep -qx RTABMAP_POINTMATCHER; then
        echo "rtabmap_pointmatcher: $installed_core уже собран с libpointmatcher — пересборка не нужна" >&2
        exit 1
    fi
    installed_version="$(sed -n 's/^#define RTABMAP_VERSION "\(.*\)"$/\1/p' "$installed_version_h")"
    echo "rtabmap_pointmatcher: установлен rtabmap $installed_version — $installed_core"

    # ── ядро rtabmap той же версии, с libpointmatcher ────────────────────────────────────────────────────────────────
    fetch "https://codeload.github.com/introlab/rtabmap/tar.gz/$RTABMAP_REF" "$RTABMAP_SHA256" "$work/rtabmap"
    # Установленное ядро должно быть собрано из ЭТИХ исходников: в пределах одной версии (0.25.2 на master introlab)
    # заголовки меняются от коммита к коммиту, а rtabmap_ros в образе собран против установленных. Сверяем все публичные
    # заголовки ядра побайтно; разошлись — образ-основу обновили без RTABMAP_REF, сборка стоит.
    installed_core_include="$(dirname "$installed_version_h")"
    mismatched=0
    while IFS= read -r -d '' header; do
        relative="${header#"$work/rtabmap/corelib/include/rtabmap/core/"}"
        if ! cmp -s "$header" "$installed_core_include/$relative"; then
            echo "rtabmap_pointmatcher: заголовок $relative в $RTABMAP_REF не тот, что установлен" >&2
            mismatched=$((mismatched + 1))
        fi
    done < <(find "$work/rtabmap/corelib/include/rtabmap/core" -type f \( -name '*.h' -o -name '*.hpp' \) -print0)
    if [ "$mismatched" -ne 0 ]; then
        echo "rtabmap_pointmatcher: $mismatched заголовков ядра не совпали — RTABMAP_REF не от установленного rtabmap" >&2
        exit 1
    fi
    # Наши правки ядра (#6302): *.patch из RTABMAP_PATCHES (по умолчанию /tmp/rtabmap_patches) по алфавиту, -p1 от
    # корня исходников. После сверки заголовков: установленные заголовки остаются прежними (rtabmap_ros образа собран
    # против них), правка меняет только собираемое ядро. Не легла — сборка стоит.
    local patches_dir="${RTABMAP_PATCHES:-/tmp/rtabmap_patches}" patch_file
    if [ -d "$patches_dir" ]; then
        for patch_file in "$patches_dir"/*.patch; do
            [ -e "$patch_file" ] || continue
            if ! patch -d "$work/rtabmap" -p1 --forward --batch < "$patch_file"; then
                echo "rtabmap_pointmatcher: правка $(basename "$patch_file") не легла на $RTABMAP_REF" >&2
                exit 1
            fi
            echo "rtabmap_pointmatcher: правка $(basename "$patch_file")"
        done
    fi
    # shellcheck disable=SC2086 # RTABMAP_CMAKE_ARGS — список опций
    cmake -S "$work/rtabmap" -B "$work/build-rtabmap" -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX="$RTABMAP_PREFIX" -DWITH_POINTMATCHER=ON $RTABMAP_CMAKE_ARGS
    cmake --build "$work/build-rtabmap" --target rtabmap_core -j "$JOBS"

    new_version_h="$(find "$work/rtabmap" "$work/build-rtabmap" -path '*/rtabmap/core/Version.h' | head -n 1)"
    new_core="$(find "$work/rtabmap" "$work/build-rtabmap" -type f -name "librtabmap_core.so.$installed_version" | head -n 1)"
    test -n "$new_version_h" && test -n "$new_core" || {
        echo "rtabmap_pointmatcher: сборка не дала Version.h или librtabmap_core.so.$installed_version" \
            "(в архиве $RTABMAP_REF другая версия?)" >&2
        exit 1
    }
    # Сверка ABI: тот же набор возможностей, плюс ровно RTABMAP_POINTMATCHER.
    added="$(comm -13 <(defines "$installed_version_h") <(defines "$new_version_h"))"
    removed="$(comm -23 <(defines "$installed_version_h") <(defines "$new_version_h"))"
    if [ "$added" != "RTABMAP_POINTMATCHER" ] || [ -n "$removed" ] || \
       ! grep -qx "#define RTABMAP_VERSION \"$installed_version\"" "$new_version_h"; then
        echo "rtabmap_pointmatcher: Version.h новой сборки отличается не только RTABMAP_POINTMATCHER" >&2
        echo "  добавлено: ${added:-—}; пропало: ${removed:-—}" >&2
        diff "$installed_version_h" "$new_version_h" >&2 || true
        exit 1
    fi

    # Без отладочных таблиц, как пакетное: статические libnabo/libpointmatcher иначе добавляют ещё ~3 МБ.
    strip --strip-unneeded "$new_core"
    install -m 0644 "$new_core" "$installed_core"
    install -m 0644 "$new_version_h" "$installed_version_h"
    ldconfig

    # Проверка по существу: умолчания rtabmap теперь те же, что на Humble.
    LD_LIBRARY_PATH="$(dirname "$installed_core"):$RTABMAP_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
        "$RTABMAP_PREFIX/bin/rtabmap-console" --params > "$work/params.txt" 2>/dev/null || true
    local expected_params=('Icp/Strategy = "1"' 'Icp/PointToPlane = "true"' 'Icp/MaxCorrespondenceDistance = "0.1"')
    # Правка 0001: порог первого кадра F2M — новый параметр ядра (умолчание -1 — как у регистрации).
    if [ -e "$patches_dir/0001-odomf2m-scan-init-min-complexity.patch" ]; then
        expected_params+=('OdomF2M/ScanInitMinComplexity = "-1.0"')
    fi
    for expected in "${expected_params[@]}"; do
        if ! grep -qF "Param: $expected" "$work/params.txt"; then
            echo "rtabmap_pointmatcher: rtabmap-console --params не показывает $expected" >&2
            grep -E '^Param: (Icp/(Strategy|PointToPlane|MaxCorrespondenceDistance)|OdomF2M/ScanInitMinComplexity) ' \
                "$work/params.txt" >&2 || true
            exit 1
        fi
    done
    echo "rtabmap_pointmatcher: $installed_core заменён сборкой с libpointmatcher $LIBPOINTMATCHER_VERSION;" \
        "умолчания Icp/Strategy=1, PointToPlane=true, MaxCorrespondenceDistance=0.1"
}

if [ "$MODE" != core ]; then
    build_deps
fi
if [ "$MODE" != deps ]; then
    build_core
fi
