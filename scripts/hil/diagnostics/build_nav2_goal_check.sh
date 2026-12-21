#!/usr/bin/env bash
# Build the HIL probe in the same Nav2 image that will load it.
set -euo pipefail

# Диагностика написана под Nav2 Humble 1.1.20 (коммит ниже и патчи того времени). В Lyrical патчи
# docker/main/nav2 перенесены на Nav2 1.5.4 (#6302) и на эти исходники не ложатся; сам диагностический патч на
# 1.5.4 не перенесён, а controller_goal_tf_fail.patch из develop удалён (Nav2 1.5 закрывает отказ TF сам).
# Нужна диагностика на Humble - запускайте этот скрипт из чекаута ветки rollback/humble-2026-12-20 (там он без
# этой проверки и с патчами 1.1.20); из develop с HIL_ROS_DISTRO=humble сборка упадёт на отсутствующем патче.
if [ "${HIL_ROS_DISTRO:-lyrical}" != humble ]; then
    echo "$(basename "$0"): диагностика под Nav2 Humble 1.1.20, на Lyrical (Nav2 1.5.4) не перенесена (#6302)" >&2
    exit 2
fi

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
COMMIT=a097086719c88f781aa59788eca29ac6ca5e56db # Пин Nav2 Humble (rollback/humble-2026-12-20); в develop Nav2 - 1.5.4.
: "${M1_GOAL_PROBE_DIR:?Set a fresh external workspace}"
: "${M1_GOAL_PROBE_IMAGE:?Set the local Nav2 image or image ID}"
image_id=$(docker image inspect -f '{{.Id}}' "$M1_GOAL_PROBE_IMAGE")
mkdir -- "$M1_GOAL_PROBE_DIR"
workspace="$(cd "$M1_GOAL_PROBE_DIR" && pwd)"
source="$workspace/navigation2-$COMMIT"
curl -fsSL "https://github.com/ros-navigation/navigation2/archive/$COMMIT.tar.gz" \
    | tar -xz -C "$workspace"
for patch in "$ROOT/docker/main/nav2/controller_goal_tf_fail.patch" \
    "$ROOT/docker/main/nav2/controller_progress_abort.patch" \
    "$ROOT/scripts/hil/diagnostics/nav2_goal_check.patch"; do
    patch -d "$source" -p1 <"$patch"
done

docker run --rm --pull never --network none --cpus=1 --memory=1300m --user "$(id -u):$(id -g)" \
    --mount "type=bind,src=$workspace,dst=/work" --workdir /work --entrypoint /bin/bash "$image_id" \
    -c 'set -eo pipefail
        source /opt/ros/humble/setup.bash
        cmake -S "/work/navigation2-$1/nav2_controller" -B /work/build -DCMAKE_BUILD_TYPE=Release
        cmake --build /work/build --target controller_server_core --parallel 1
        cp /work/build/libcontroller_server_core.so /work/libcontroller_server_core.so
        ldd -r /work/libcontroller_server_core.so > /work/ldd.log
        if grep -E "not found|undefined symbol" /work/ldd.log; then exit 1; fi' _ "$COMMIT"
printf '%s\n' "$image_id" >"$workspace/nav2_image_id"
(cd "$workspace" && sha256sum libcontroller_server_core.so >probe.sha256)
printf 'M1_GOAL_PROBE_DIR=%s\n' "$workspace"
