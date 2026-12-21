#!/usr/bin/env bash
# 3D-съёмка комнаты камерой OAK-D (#5311): взвод записи, остановка и сохранение на роботе. Запуск на Vision Pi
# (пользователь в группе docker, sudo не нужен):
#
#   bash ~/rob_box_project/docker/vision/scripts/oak-d/scan3d.sh arm [--minutes 20] [--name мастерская]
#   bash ~/rob_box_project/docker/vision/scripts/oak-d/scan3d.sh status
#   bash ~/rob_box_project/docker/vision/scripts/oak-d/scan3d.sh stop
#   bash ~/rob_box_project/docker/vision/scripts/oak-d/scan3d.sh save
#
# arm   — scan3d_record.py в контейнере oak-d через ros_tool.sh: пишет `ros2 bag` (mcap), только пока робот едет или
#         крутится (колёса или ICP), плюс несколько секунд неподвижного кадра в начале. Ход сам скрипт не подаёт:
#         везёт робота Nav2, пульт или человек. Взвод кончается по сроку --minutes или по `stop`.
# stop  — досрочный конец взвода (файл stop в каталоге записи).
# save  — после конца взвода копирует запись из /tmp контейнера в ~/scan3d/<имя> хоста и убирает её из контейнера:
#         /tmp контейнера пропадает при пересоздании oak-d, каталог хоста живёт до ручного удаления.
#
# Копия на ПК: scp -r ros2@10.1.1.21:scan3d/<имя> . (21.12.2026 по Wi-Fi — 3,7 МБ/с). Облако, кубики и план на ПК
# собирает scripts/scan3d/build_cloud.py. Цена записи для Vision: oak-d 75 % ядра вместо 50 % (кодирование
# compressedDepth), около 2,2 МБ/с на диск.
set -euo pipefail

CONTAINER=oak-d
REMOTE_ROOT=/tmp/scan3d
HOST_ROOT="${SCAN3D_HOST_ROOT:-$HOME/scan3d}"
CURRENT="$HOST_ROOT/.current"
MIN_FREE_MB=2048

usage() {
  sed -n '2,20p' "$0" >&2
  exit 2
}

stamp() { date -u +%H:%M:%SZ; }

recorder_running() {
  docker exec "$CONTAINER" pgrep -f '[s]can3d_record.py' > /dev/null 2>&1
}

current_name() {
  [ -f "$CURRENT" ] || { echo "запись не взводилась: нет $CURRENT" >&2; exit 1; }
  cat "$CURRENT"
}

cmd_arm() {
  local minutes=20 name
  name="scan_$(date -u +%Y%m%dT%H%MZ)"
  while [ $# -gt 0 ]; do
    case "$1" in
      --minutes) minutes="$2"; shift ;;
      --name) name="$2"; shift ;;
      *) echo "неизвестный ключ: $1" >&2; exit 2 ;;
    esac
    shift
  done
  case "$minutes" in "" | *[!0-9]*) echo "--minutes: нужно целое число минут" >&2; exit 2 ;; esac
  case "$name" in "" | *[!A-Za-z0-9_.-]*) echo "--name: только латиница, цифры, _ . -" >&2; exit 2 ;; esac
  [ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" = "true" ] \
    || { echo "FAIL: контейнер $CONTAINER не запущен" >&2; exit 1; }
  if recorder_running; then
    echo "FAIL: запись уже взведена ($(cat "$CURRENT" 2>/dev/null || echo '?')); сначала stop и save" >&2
    exit 1
  fi
  local free_mb
  free_mb=$(df -Pm / | awk 'NR == 2 {print $4}')
  [ "$free_mb" -ge "$MIN_FREE_MB" ] || { echo "FAIL: на диске свободно $free_mb МБ, нужно $MIN_FREE_MB" >&2; exit 1; }
  if [ -e "$HOST_ROOT/$name" ]; then
    echo "FAIL: $HOST_ROOT/$name уже есть — другое --name" >&2
    exit 1
  fi
  mkdir -p "$HOST_ROOT"
  echo "$name" > "$CURRENT"
  local seconds=$(( minutes * 60 ))
  nohup docker exec "$CONTAINER" /ros_scripts/ros_tool.sh -t $(( seconds + 60 )) \
    python3 /scripts/scan3d_record.py --seconds "$seconds" --out "$REMOTE_ROOT/$name" \
    > "$HOST_ROOT/$name.log" 2>&1 < /dev/null &
  sleep 8
  echo "$(stamp) взведено на $minutes мин: $name, журнал $HOST_ROOT/$name.log"
  tail -n 3 "$HOST_ROOT/$name.log"
}

cmd_status() {
  local name
  name="$(current_name)"
  echo "$(stamp) запись $name, взвод: $(recorder_running && echo идёт || echo кончен)"
  tail -n 6 "$HOST_ROOT/$name.log" 2>/dev/null || true
  docker exec "$CONTAINER" sh -c "du -sm $REMOTE_ROOT/$name/seg* 2>/dev/null" || true
}

cmd_stop() {
  local name
  name="$(current_name)"
  docker exec "$CONTAINER" touch "$REMOTE_ROOT/$name/stop"
  local waited=0
  while recorder_running && [ "$waited" -lt 30 ]; do
    sleep 1
    waited=$(( waited + 1 ))
  done
  tail -n 2 "$HOST_ROOT/$name.log"
}

cmd_save() {
  local name
  name="$(current_name)"
  if recorder_running; then
    echo "FAIL: взвод ещё идёт — сначала stop" >&2
    exit 1
  fi
  docker exec "$CONTAINER" test -d "$REMOTE_ROOT/$name" \
    || { echo "FAIL: в контейнере нет $REMOTE_ROOT/$name (oak-d пересоздан?)" >&2; exit 1; }
  docker cp "$CONTAINER:$REMOTE_ROOT/$name" "$HOST_ROOT/$name"
  mv "$HOST_ROOT/$name.log" "$HOST_ROOT/$name/record.log"
  rm -f "$HOST_ROOT/$name/stop"
  docker exec "$CONTAINER" rm -rf "$REMOTE_ROOT/$name"
  rm -f "$CURRENT"
  echo "$(stamp) сохранено на роботе: $HOST_ROOT/$name ($(du -sh "$HOST_ROOT/$name" | cut -f1))"
  echo "на ПК: scp -r $(id -un)@$(hostname -I | awk '{print $1}'):${HOST_ROOT#"$HOME"/}/$name ."
}

[ $# -ge 1 ] || usage
command="$1"
shift
case "$command" in
  arm) cmd_arm "$@" ;;
  status) cmd_status ;;
  stop) cmd_stop ;;
  save) cmd_save ;;
  *) usage ;;
esac
