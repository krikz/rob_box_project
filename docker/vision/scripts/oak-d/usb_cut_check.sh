#!/usr/bin/env bash
# Обрыв USB OAK-D и восстановление — эпик #6302, строка «Vision, OAK-D Lite» («нужны кадры и восстановление после
# обрыва USB»), #4532. Ход под проверкой: обрыв → сторож кадров (oak_frame_watchdog.py: X_LINK_ERROR в журнале
# драйвера или кадр старше 30 с) → выход start_oak_d.sh → `restart: unless-stopped` поднимает oak-d → кадры.
# Скрипт меряет время каждого шага и сам не чинит ничего, кроме стоп-условия.
#
# Запуск на Vision Pi (пользователь в группе docker, sudo не нужен):
#   bash ~/rob_box_project/docker/vision/scripts/oak-d/usb_cut_check.sh           # только проверки до опыта
#   bash ~/rob_box_project/docker/vision/scripts/oak-d/usb_cut_check.sh --yes     # программный обрыв
#   bash ~/rob_box_project/docker/vision/scripts/oak-d/usb_cut_check.sh --manual  # кабель выдёргивает человек
#
# Программный обрыв: `authorized` 0 → пауза → 1 у порта OAK-D (idVendor 03e7) из привилегированного контейнера на
# образе oak-d. Ядро отключает устройство, как при выдёргивании, но питание камеры остаётся и прошивка в ней живёт —
# этим настоящее выдёргивание (--manual) и отличается. Потолочная камера и другие порты не трогаются.
#
# Стоп-условие: за --limit-sec после обрыва кадров нет → `docker restart oak-d` (ручной возврат), код выхода 1.
# Опции: --off-sec N (5) — пауза между 0 и 1; --limit-sec N (180).
set -uo pipefail

OFF_SEC=5
LIMIT_SEC=180
MODE="check"
CONTAINER=oak-d
HEARTBEAT=/tmp/oak_frame_heartbeat
DRIVER_LOG=/tmp/oak_driver.log

while [ $# -gt 0 ]; do
  case "$1" in
    --yes) MODE="cut" ;;
    --manual) MODE="manual" ;;
    --off-sec) OFF_SEC="$2"; shift ;;
    --limit-sec) LIMIT_SEC="$2"; shift ;;
    *) echo "неизвестный ключ: $1" >&2; exit 2 ;;
  esac
  shift
done

now() { date +%s; }
stamp() { date -u +%H:%M:%SZ; }

# Порт OAK-D: устройства Luxonis/Movidius (idVendor 03e7) — «порт idProduct» построчно.
oak_devices() {
  local dev
  for dev in /sys/bus/usb/devices/*; do
    [ -f "$dev/idVendor" ] || continue
    if [ "$(cat "$dev/idVendor")" = "03e7" ]; then
      echo "$(basename "$dev") $(cat "$dev/idProduct")"
    fi
  done
}

# Доступные хосту: выдернутое устройство пропадает из sysfs, а отключённое (`authorized` 0) остаётся в нём без
# конфигурации — оба случая для драйвера одно и то же.
oak_available() {
  local port product
  while read -r port product; do
    [ -n "$port" ] || continue
    if [ "$(cat "/sys/bus/usb/devices/$port/authorized" 2>/dev/null)" = "1" ] \
      && [ -n "$(cat "/sys/bus/usb/devices/$port/bConfigurationValue" 2>/dev/null)" ]; then
      echo "$port $product"
    fi
  done < <(oak_devices)
}

oak_state() {
  docker inspect -f '{{.State.Status}} {{.RestartCount}} {{.State.StartedAt}} {{if .State.Health}}{{.State.Health.Status}}{{else}}none{{end}}' \
    "$CONTAINER" 2>/dev/null || echo "missing 0 - none"
}

heartbeat_mtime() {
  docker exec "$CONTAINER" stat -c %Y "$HEARTBEAT" 2>/dev/null || echo 0
}

restarts_of() {
  docker inspect -f '{{.RestartCount}}' "$1" 2>/dev/null || echo "?"
}

# --- проверки до опыта (только чтение) ---
mapfile -t DEVICES < <(oak_devices)
if [ "${#DEVICES[@]}" -ne 1 ]; then
  echo "FAIL: устройств 03e7 должно быть ровно одно, найдено ${#DEVICES[@]}: ${DEVICES[*]:-нет}" >&2
  exit 1
fi
PORT="${DEVICES[0]%% *}"
PRODUCT="${DEVICES[0]##* }"
read -r STATUS0 RESTARTS0 STARTED0 HEALTH0 <<< "$(oak_state)"
HB0="$(heartbeat_mtime)"
HB_AGE=$(( $(now) - HB0 ))
HAILO0="$(restarts_of vision-hailo)"
FACE0="$(restarts_of vision-face)"
echo "$(stamp) OAK-D: порт $PORT, 03e7:$PRODUCT, скорость $(cat "/sys/bus/usb/devices/$PORT/speed") Мбит/с"
echo "$(stamp) $CONTAINER: $STATUS0, health $HEALTH0, перезапусков $RESTARTS0, старт $STARTED0, кадр $HB_AGE с назад"
echo "$(stamp) перезапусков до опыта: vision-hailo $HAILO0, vision-face $FACE0"
if [ "$STATUS0" != "running" ] || [ "$HB_AGE" -gt 5 ]; then
  echo "FAIL: до опыта камера должна давать кадры (running, кадр не старше 5 с)" >&2
  exit 1
fi
if [ "$MODE" = "check" ]; then
  echo "только проверки; обрыв — с --yes (программный) или --manual (человек)"
  exit 0
fi

# Возврат порта, если скрипт прервали между 0 и 1 (иначе камера останется отключённой до перезагрузки платы).
IMAGE="$(docker inspect -f '{{.Config.Image}}' "$CONTAINER")"
# shellcheck disable=SC2329  # зовёт trap EXIT
restore_port() {
  if [ "$MODE" = "cut" ] && [ "$(cat "/sys/bus/usb/devices/$PORT/authorized" 2>/dev/null)" = "0" ]; then
    echo "$(stamp) порт $PORT остался отключённым — включаю обратно" >&2
    docker run --rm --privileged --network none -v /sys:/sys --entrypoint sh "$IMAGE" \
      -c "echo 1 > /sys/bus/usb/devices/$PORT/authorized"
  fi
}
trap restore_port EXIT

# --- обрыв ---
T0="$(now)"
T_GONE=""
T_BACK=""
BACK_PRODUCT=""
T_RESTART=""
T_FRAME=""
LAST_LOG=""
HELPER_PID=""
if [ "$MODE" = "cut" ]; then
  echo "$(stamp) обрыв: $PORT authorized 0 → ${OFF_SEC} с → 1 (образ $IMAGE)"
  docker run --rm --privileged --network none --name "oak-usb-cut-$$" -v /sys:/sys --entrypoint sh "$IMAGE" \
    -c "echo 0 > /sys/bus/usb/devices/$PORT/authorized && sleep $OFF_SEC && echo 1 > /sys/bus/usb/devices/$PORT/authorized" &
  HELPER_PID=$!
  for _ in 1 2 3 4 5 6 7 8 9 10; do
    [ "$(cat "/sys/bus/usb/devices/$PORT/authorized")" = "0" ] && break
    sleep 0.5
  done
  if [ "$(cat "/sys/bus/usb/devices/$PORT/authorized")" != "0" ]; then
    wait "$HELPER_PID"
    echo "FAIL: обрыв не случился — authorized у $PORT не стал 0 (код контейнера обрыва $?)" >&2
    exit 1
  fi
else
  echo "$(stamp) выдерни кабель OAK-D; вставь обратно через ~5 с. Жду до ${LIMIT_SEC} с"
fi

while :; do
  T=$(( $(now) - T0 ))
  PRESENT="$(oak_available | head -n 1)"
  if [ -z "$T_GONE" ] && [ -z "$PRESENT" ]; then
    T_GONE="$T"
    echo "$(stamp) +${T} с: OAK-D отключена от хоста"
  elif [ -n "$T_GONE" ] && [ -z "$T_BACK" ] && [ -n "$PRESENT" ]; then
    T_BACK="$T"
    BACK_PRODUCT="${PRESENT##* }"
    echo "$(stamp) +${T} с: устройство вернулось: ${PRESENT% *} 03e7:$BACK_PRODUCT"
  fi
  read -r STATUS RESTARTS STARTED _ <<< "$(oak_state)"
  if [ -z "$T_RESTART" ] && { [ "$RESTARTS" != "$RESTARTS0" ] || [ "$STARTED" != "$STARTED0" ]; }; then
    T_RESTART="$T"
    echo "$(stamp) +${T} с: $CONTAINER перезапущен ($STATUS, перезапусков $RESTARTS0 → $RESTARTS)"
  fi
  if [ -z "$T_RESTART" ] && [ "$STATUS" = "running" ]; then
    # Журнал драйвера этого запуска: после рестарта start_oak_d.sh его обнулит.
    LAST_LOG="$(docker exec "$CONTAINER" tail -c 6000 "$DRIVER_LOG" 2>/dev/null || true)"
  fi
  if [ -n "$T_BACK" ] && [ "$STATUS" = "running" ]; then
    HB="$(heartbeat_mtime)"
    if [ "$HB" -gt $(( T0 + T_BACK )) ]; then
      T_FRAME=$(( HB - T0 ))
      echo "$(stamp) +${T_FRAME} с: первый кадр после обрыва"
      break
    fi
  fi
  if [ "$T" -ge "$LIMIT_SEC" ]; then
    break
  fi
  sleep 1
done
if [ -n "$HELPER_PID" ]; then
  wait "$HELPER_PID" || echo "WARN: контейнер обрыва вышел с ошибкой" >&2
fi

# --- итог ---
echo "== журнал драйвера до рестарта (ошибки, последние 8) =="
printf '%s\n' "$LAST_LOG" | grep -E 'X_LINK|ERROR|rror|xception|disconnect' | tail -n 8 | cut -c1-220
echo "== docker logs $CONTAINER с начала опыта (сторож и start_oak_d) =="
docker logs --since "$T0" "$CONTAINER" 2>&1 | grep -E 'start_oak_d|oak_frame_watchdog|сторож|кадр старше' \
  | tail -n 12 | cut -c1-220
echo "== журнал драйвера сейчас (подключение) =="
docker exec "$CONTAINER" grep -E 'connected|USB SPEED|Device type|Driver ready|X_LINK|ERROR' "$DRIVER_LOG" 2>/dev/null \
  | tail -n 8 | cut -c1-220
RC=0
if [ -n "$T_FRAME" ]; then
  echo "PASS: кадры вернулись через ${T_FRAME} с после обрыва (устройство пропало +${T_GONE:-?} с, вернулось +${T_BACK:-?} с, 03e7:${BACK_PRODUCT:-?}; рестарт oak-d +${T_RESTART:-без рестарта} с)"
else
  RC=1
  echo "FAIL: за ${LIMIT_SEC} с кадров нет (пропало +${T_GONE:-?} с, вернулось +${T_BACK:-?} с, рестарт +${T_RESTART:-нет} с) — docker restart $CONTAINER"
  docker restart "$CONTAINER" >/dev/null
  T1="$(now)"
  while [ $(( $(now) - T1 )) -lt 150 ]; do
    if [ "$(heartbeat_mtime)" -gt "$T1" ]; then
      echo "$(stamp) после ручного рестарта кадры пошли через $(( $(now) - T1 )) с"
      break
    fi
    sleep 2
  done
fi
echo "перезапусков за опыт: oak-d $RESTARTS0 → $(restarts_of "$CONTAINER"), vision-hailo $HAILO0 → $(restarts_of vision-hailo), vision-face $FACE0 → $(restarts_of vision-face)"
exit "$RC"
