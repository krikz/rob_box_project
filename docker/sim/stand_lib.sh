# shellcheck shell=bash
# Общее у стендов сима одной командой (run_coverage.sh, run_follow_bench.sh, run_map_layer_bench.sh): свой
# compose-проект, карта rtabmap между фазами, посадка робота на неё, журналы. Подключается через source, сам ничего не
# запускает.
#
# Скрипт задаёт до source:
#   project              compose-проект
#   compose=(-f …)       его файлы
#   SIM_PREFIX           префикс контейнеров, экспортирован
#   runner, runner_path  сервис, в котором идут команды стенда, и каталог, куда в нём смонтирован rob_box_sim чекаута
# и до первого up:
#   out                  каталог прогона с maps/ и logs/; его maps/ — это /maps у rtabmap и nav2

phase=start

dc() { docker compose -p "$project" "${compose[@]}" "$@"; }
stamp() { date -u +%FT%TZ; }
die() { echo "❌ $*" >&2; exit 1; }
quiet() { grep --line-buffered -v -i -E 'zenoh|^\s*$' || true; }

# Второй прогон с тем же проектом снёс бы стек первого: down ниже чистит то, что осталось от убитого прогона.
# Кого скрипт запустил сам, того пропускает (STAND_LOCKED).
take_lock() {  # <файл замка> <что уже идёт>
    [ -z "${STAND_LOCKED:-}" ] || return 0
    exec 9> "$1"
    flock -n 9 || die "в проекте $project $2 уже идёт (рядом — с другими SIM_PROJECT и SIM_PREFIX)"
    export STAND_LOCKED=1
}

# Журналы фазы. Контейнера уже нет — записанное раньше не трогаем: ошибка после down зовёт save_logs второй раз.
save_logs() {
    for service in gazebo rtabmap nav2 followpath-watchdog proximity-guard twist-mux map-layer; do
        docker inspect "$SIM_PREFIX-$service" > /dev/null 2>&1 || continue
        docker logs -t "$SIM_PREFIX-$service" > "$out/logs/$phase-$service.log" 2>&1 || true
    done
}

# Только свой проект: рядом на машине могут идти другие стенды.
down() { dc --profile bench down -v --remove-orphans > /dev/null 2>&1 || true; }

# Службы стека, которые уже не работают. Nav2 healthy ещё не значит, что стек цел: без followpath-watchdog нет
# финального подъезда к цели (YawAtGoal) и сторожа сирот, без proximity-guard — стопа у препятствия. Робот так не ездит.
fallen() { dc ps -a --status exited --status dead --services 2> /dev/null | paste -sd ' '; }

# Команда в сервисе стенда; rob_box_sim — из чекаута: /ws/install образа стоит в PYTHONPATH впереди, пока не
# отработал вход контейнера.
in_stand() {
    dc run --rm --no-deps -T --name "$SIM_PREFIX-$runner" "$runner" /ros_scripts/ros_with_namespace.sh \
        bash -c "PYTHONPATH=$runner_path:\$PYTHONPATH exec \"\$@\"" _ "$@"
}

# Журналы фазы называются её именем: стек, который за прогон поднимают в одном режиме не раз, даёт каждому своё.
up() {  # <mapping|localization> [имя фазы]
    phase="${2:-$1}"
    echo "=== $phase ($(stamp)) → $out"
    SIM_RTABMAP_MODE="$1" dc up -d --no-build > "$out/logs/$phase-up.log" 2>&1 \
        || { tail -n 20 "$out/logs/$phase-up.log" >&2; die "стек не поднялся ($out/logs/$phase-up.log)"; }
    local dead health
    for _ in $(seq 1 "$(( ${SIM_UP_TIMEOUT:-240} / 5 ))"); do
        dead="$(fallen)"
        [ -z "$dead" ] || die "стек не цел, упали: $dead (журналы — $out/logs)"
        health="$(docker inspect -f '{{.State.Health.Status}}' "$SIM_PREFIX-nav2" 2>/dev/null || true)"
        [ "$health" != healthy ] || return 0
        sleep 5
    done
    dc ps -a
    die "nav2 не стал healthy за ${SIM_UP_TIMEOUT:-240} с (журналы — $out/logs)"
}

# Конец картографии: база — в $out/maps/rtabmap.db, стек погашен.
save_map() {
    docker stop -t 150 "$SIM_PREFIX-rtabmap" > /dev/null  # базу rtabmap пишет при остановке
    save_logs
    down
    [ -s "$out/maps/rtabmap.db" ] || die "rtabmap не записал базу ($out/logs/mapping-rtabmap.log)"
}

# В localization стоящий робот карты не получает, пока rtabmap не знает позы. На роботе позу шлёт pose_keeper, здесь
# она известна: спавн (0, 0, 0) — начало карты.
seat_robot() {
    in_stand /ros_scripts/ros_tool.sh -t 30 ros2 topic pub --once -w 1 /rtabmap/initialpose \
        geometry_msgs/msg/PoseWithCovarianceStamped \
        '{header: {frame_id: map}, pose: {pose: {orientation: {w: 1.0}}}}' > /dev/null 2>&1 || true
    for _ in $(seq 1 12); do
        sleep 5
        # grep без -q: с pipefail ранний выход grep обрывает docker logs, и найденная строка читается как «нет».
        if docker logs "$SIM_PREFIX-nav2" 2>&1 | grep -a 'StaticLayer: Resizing' > /dev/null; then return 0; fi
    done
    die "Nav2 не получил карту из базы ($out/logs)"
}
