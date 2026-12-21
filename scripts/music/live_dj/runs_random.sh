#!/bin/bash
# на Sound Pi: скопировать каталог live_dj целиком (или задать THEMES_FILE) и
#   nohup bash <каталог live_dj>/runs_random.sh <каталог результата> [seed] &
# Как runs.sh, но 5 СЛУЧАЙНЫХ мелодий из RTTTL-архива (ADR-0149 §7.1, A16): тема = название мелодии.
# Сид выбора печатается и пишется в index.txt первой строкой - публиковать вместе с результатом.
# Темы выбирает diversity.py --pick (хост или контейнер voice-assistant с rob_box_mcp_tools); можно задать вручную:
#   THEMES_FILE=/tmp/themes.txt (по теме на строку, 5 строк).
D="${1:?usage: runs_random.sh <result_dir> [seed]}"; SEED="${2:-$(date +%s)}"
HERE=$(cd "$(dirname "$0")" && pwd)
rm -rf "$D"; mkdir -p "$D"
if [ -n "$THEMES_FILE" ]; then
  mapfile -t THEMES < "$THEMES_FILE"
else
  # diversity.py и v2log.py в образе нет (#6428): Dockerfile копирует только src/, compose каталог scripts/ не
  # монтирует. Кладём их в контейнер на время выбора - как dj_set_v2.sh кладёт accept.py.
  for f in diversity.py v2log.py; do
    [ -f "$HERE/$f" ] || { echo "рядом со скриптом нет $f: скопируй каталог live_dj целиком или задай THEMES_FILE" >&2; exit 2; }
  done
  docker exec voice-assistant mkdir -p /tmp/live_dj
  docker cp "$HERE/diversity.py" voice-assistant:/tmp/live_dj/diversity.py
  docker cp "$HERE/v2log.py" voice-assistant:/tmp/live_dj/v2log.py
  # \${ROS_DISTRO:-lyrical} экранирован: его подставляет оболочка контейнера (дистрибутив образа), $SEED - этот скрипт.
  mapfile -t THEMES < <(docker exec -e PYTHONUTF8=1 voice-assistant bash -lc "source /opt/ros/\${ROS_DISTRO:-lyrical}/setup.bash; source /ws/install/setup.bash; cd /tmp/live_dj && python3 diversity.py --pick 5 --seed $SEED")
fi
[ "${#THEMES[@]}" -eq 5 ] || { echo "нужно 5 тем, получено ${#THEMES[@]}" >&2; exit 1; }
echo "=== SEED $SEED themes: ${THEMES[*]}" | tee -a "$D"/index.txt
inj(){ docker exec -e T="$1" voice-assistant bash -lc 'source /opt/ros/${ROS_DISTRO:-lyrical}/setup.bash; source /ws/install/setup.bash; ros2 topic pub --once /voice/stt/utterance rob_box_dialog_msgs/msg/Utterance "{text: \"$T\", source: respeaker}" >/dev/null 2>&1'; }
i=0
for T in "${THEMES[@]}"; do
  i=$((i+1))
  inj "Робот останови музыку"; sleep 15
  S=$(date -u +%Y-%m-%dT%H:%M:%SZ); echo "=== SET $i '$T' start $S" >> "$D"/index.txt
  docker exec supercollider sh -c "rm -f /tmp/r$i.wav; jack_rec -f /tmp/r$i.wav -d 360 -b 16 jack:out_1 jack:out_2 >/dev/null 2>&1" &
  sleep 1; inj "Робот включи диджей сет на тему $T"
  wait
  docker cp supercollider:/tmp/r$i.wav "$D"/r$i.wav; docker exec supercollider rm -f /tmp/r$i.wav
  docker logs voice-assistant --since "$S" > "$D"/set$i.full.log 2>&1
  echo "=== SET $i done $(date -u +%H:%M:%SZ)" >> "$D"/index.txt
done
inj "Робот останови музыку"
echo "=== ALL DONE $(date -u +%H:%M:%SZ)" >> "$D"/index.txt
