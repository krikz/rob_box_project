#!/bin/bash
# The controller_server of a nav2 image against a synthetic world (#5551).
#
#   scripts/nav2/controller_image_check/run.sh <image> <output directory> [scene...]
#
# Without scenes all of them run. One line per scene: PASS or FAIL, the goal
# status and the time to it. Exit code 1 when a scene does not match its
# expectation. The image is arm64: on an x86 host docker needs qemu binfmt.
# What the check covers and what it does not: README.md next to this file.
set -u

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repository="$(cd "$here/../../.." && pwd)"

if [ "$#" -lt 2 ]; then
    sed -n '2,9p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//' >&2
    exit 2
fi
image="$1"
output="$2"
shift 2

mkdir -p "$output"
output="$(cd "$output" && pwd)"

docker run --rm --platform linux/arm64 --network none --no-healthcheck \
    --user "$(id -u):$(id -g)" \
    -e HOME=/tmp \
    -e CHECK_IMAGE="$image" \
    -v "$repository/docker/main/config:/config:ro" \
    -v "$here:/check:ro" \
    -v "$output:/out" \
    "$image" bash /check/inside.sh "$@" | tee "$output/run.log"
exit "${PIPESTATUS[0]}"
