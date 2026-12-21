#!/bin/bash
# Restart all 4 билд-раннера + поднять 5-8 (root-owned workspace сначала чистится через docker)
set -e
cd /home/ros2/rob_box_project/docker/build

# Чистильщик root-owned workspace — образ самих раннеров: он есть на машине всегда и не зависит от
# дистрибутива ROS (раньше брался voice-assistant-humble-test — после перевода на Lyrical его не будет).
CLEANER_IMAGE="$(docker inspect -f '{{.Config.Image}}' build-github-runner-1)"

echo "=== Restart existing 1-4 ==="
docker stop build-github-runner-1 build-github-runner-2 build-github-runner-3 build-github-runner-4 2>&1 | tail -4

# Чистим root-owned workspace docker-контейнером
for i in 1 2 3 4; do
  echo "--- clean runner $i ---"
  docker run --rm --user 0 --entrypoint sh -v "$(pwd)/data/runner$i:/ws" "$CLEANER_IMAGE" -c 'rm -rf /ws/_work && echo CLEANED' 2>&1 | tail -1
done

# Запускаем все 8
echo "=== Up 1-8 ==="
docker compose up -d github-runner-1 github-runner-2 github-runner-3 github-runner-4 github-runner-5 github-runner-6 github-runner-7 github-runner-8 2>&1 | tail -3

sleep 25
echo "=== status ==="
docker ps --format '{{.Names}} {{.Status}}' | grep github-runner | sort
