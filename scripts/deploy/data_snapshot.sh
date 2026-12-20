#!/usr/bin/env bash
# ============================================================================
# data_snapshot.sh — снимок данных платы перед сменой дистрибутива ROS и возврат из него (issue #6302).
#
# Зачем. Контейнеры пишут в каталоги внутри чекаута платы: карты и база RTAB-Map (Main Pi), галерея лиц
# (Vision Pi), память голоса (Sound Pi). Программы нового дистрибутива могут переписать файл так, что прежние
# его не откроют. Откат образов возвращает программы, но не данные.
#
# Что считается данными. Каталоги чекаута docker/<плата>/…, которые контейнеры стека подключают на запись
# (bind, RW). Список берётся у самих контейнеров, а не зашит здесь: новый том попадёт в снимок сам. Тома docker
# и каталоги вне docker/<плата> в снимок не входят (журнал позиций promtail, сэмплы Renardo из /opt).
#
# Запуск — на плате. Чекаут платы не нужен, скрипт можно подать по ssh:
#   ssh ros2@<плата> 'SUDO_PASSWORD=… bash -s -- take before-lyrical main' < scripts/deploy/data_snapshot.sh
#
#   data_snapshot.sh take <имя> <плата>      снять копию. Стек может работать: базы SQLite копируются средствами
#                                            SQLite (согласованная копия при живом писателе), остальное — tar
#   data_snapshot.sh dirs <плата>            назвать каталоги данных платы, по строке, и ничего не снимать
#   data_snapshot.sh list                    какие снимки лежат на плате
#   data_snapshot.sh verify <имя> <плата>    суммы файлов снимка сходятся с записанными
#   data_snapshot.sh restore <имя> <плата>   вернуть данные из снимка. Только при снятом стеке платы. Нынешние
#                                            каталоги не удаляются: переезжают в снимок, в replaced-<время>/
#
# take не перезаписывает: снимок «до» нельзя заменить снимком, снятым после того, как новый дистрибутив поработал
# с данными.
#
# Снимок при снятом стеке. Каталоги называют контейнеры, а после `compose down` контейнеров нет. Поэтому
# выкатка спрашивает `dirs` до остановки и отдаёт ответ в `take` через DATA_SNAPSHOT_DIRS (distro_switch.sh stop).
#
# Окружение:
#   SUDO_PASSWORD           пароль sudo (файлы данных принадлежат root: их создаёт docker); без него — sudo -n
#   DATA_SNAPSHOT_DIRS      каталоги данных для take, через пробел или по строке; задано — контейнеры не спрашиваются
#   ROBBOX_SNAPSHOT_ROOT    где лежат снимки (по умолчанию $HOME/robbox-snapshots)
#   ROBBOX_PROJECT_DIR      чекаут платы (по умолчанию $HOME/rob_box_project)
#   DATA_SNAPSHOT_NO_SUDO   1 — работать без sudo (тесты; на плате файлы root не прочитаются)
#
# Коды возврата: 0 — готово; 1 — отказ или снимок неполный, причина в выводе; 2 — скрипт вызван неверно.
# Тесты: scripts/deploy/tests/test_data_snapshot.py.
# ============================================================================

set -uo pipefail

SNAPSHOTS="${ROBBOX_SNAPSHOT_ROOT:-$HOME/robbox-snapshots}"
PROJECT="${ROBBOX_PROJECT_DIR:-$HOME/rob_box_project}"

usage() {
    echo "data_snapshot.sh: $1" >&2
    echo "  data_snapshot.sh take <имя> <плата> | verify <имя> <плата> | restore <имя> <плата>" >&2
    echo "  data_snapshot.sh dirs <плата> | list" >&2
    exit 2
}

say() { echo "data_snapshot: $*"; }

check_name() {
    [[ "$1" =~ ^[a-z0-9][a-z0-9._-]*$ ]] \
        || usage "'$1' — имя из строчных латинских букв, цифр, точки, дефиса и подчёркивания"
}

check_board() {
    case "$1" in
        main | sound | vision) ;;
        *) usage "'$1' — плата main, sound или vision" ;;
    esac
}

as_root() {
    if [ "$(id -u)" -eq 0 ] || [ "${DATA_SNAPSHOT_NO_SUDO:-0}" = 1 ]; then
        "$@"
    elif [ -n "${SUDO_PASSWORD:-}" ]; then
        printf '%s\n' "$SUDO_PASSWORD" | sudo -S -p '' "$@"
    else
        sudo -n "$@"
    fi
}

# Каталоги данных платы относительно docker/<плата>, по строке. Вложенный в уже названный каталог не повторяется.
data_dirs() {
    local role_dir="$1" board="$2" containers
    containers="$(docker ps -aq --filter "label=com.docker.compose.project=$board")" || return 1
    [ -n "$containers" ] || return 0
    # shellcheck disable=SC2086  # список ID — отдельными словами
    docker inspect -f '{{range .Mounts}}{{if and .RW (eq .Type "bind")}}{{println .Source}}{{end}}{{end}}' \
        $containers \
        | sed -n "s|^$role_dir/||p" | sed '/^$/d' | sort -u \
        | awk '{ for (i in kept) if (index($0, kept[i] "/") == 1) next; kept[NR] = $0; print }'
}

# Помощник: согласованные копии баз SQLite. Файл узнаётся по заголовку, а не по имени.
sqlite_helper() {
    cat << 'PYTHON'
import os
import sqlite3
import sys

role_dir, destination, directories = sys.argv[1], sys.argv[2], sys.argv[3:]
failed = 0
for directory in directories:
    for folder, _subfolders, files in os.walk(os.path.join(role_dir, directory)):
        for name in sorted(files):
            path = os.path.join(folder, name)
            try:
                with open(path, "rb") as handle:
                    if handle.read(16) != b"SQLite format 3\x00":
                        continue
            except OSError:
                continue
            relative = os.path.relpath(path, role_dir)
            target = os.path.join(destination, relative)
            os.makedirs(os.path.dirname(target), exist_ok=True)
            try:
                source = sqlite3.connect(f"file:{path}?mode=ro", uri=True, timeout=30)
                copy = sqlite3.connect(target)
                with copy:
                    source.backup(copy)
                check = copy.execute("PRAGMA integrity_check").fetchone()[0]
                copy.close()
                source.close()
                if check != "ok":
                    raise sqlite3.DatabaseError(f"integrity_check: {check}")
                print(f"SQLITE_OK={relative}")
            except sqlite3.Error as error:
                failed += 1
                print(f"SQLITE_FAILED={relative}: {error}")
sys.exit(1 if failed else 0)
PYTHON
}

take() {
    local name="$1" board="$2" role_dir="$PROJECT/docker/$2" dest="$SNAPSHOTS/$1/$2"
    local dirs=() line helper complete=0 sqlite_report tar_log tar_rc
    if [ -e "$dest" ]; then
        say "снимок $name/$board уже есть ($dest) — не перезаписываю. Возьмите другое имя"
        return 1
    fi
    [ -d "$role_dir" ] || { say "нет каталога $role_dir"; return 1; }
    while IFS= read -r line; do
        [ -n "$line" ] && [ -e "$role_dir/$line" ] && dirs+=("$line")
    done < <(
        if [ -n "${DATA_SNAPSHOT_DIRS:-}" ]; then
            tr -s ' \t' '\n' <<< "$DATA_SNAPSHOT_DIRS"
        else
            data_dirs "$role_dir" "$board"
        fi
    )
    if [ "${#dirs[@]}" -eq 0 ]; then
        say "у стека $board нет каталогов данных на запись в $role_dir" \
            "(контейнеров нет или docker не ответил) — снимок не сделан"
        return 1
    fi
    mkdir -p "$dest/sqlite" || { say "не создан $dest"; return 1; }
    say "$name/$board: каталоги ${dirs[*]}"
    # Код 1 у tar — «файл менялся, пока его читали»: при работающем стеке это ожидаемо, архив при этом записан.
    tar_log="$(as_root tar -C "$role_dir" --numeric-owner -cpf "$dest/files.tar" "${dirs[@]}" 2>&1)"
    tar_rc=$?
    if [ "$tar_rc" -eq 1 ]; then
        say "файлы менялись, пока tar их читал (стек работает); базы SQLite ниже скопированы отдельно и согласованно:"
        head -n 10 <<< "$tar_log" | sed 's/^/  /'
    elif [ "$tar_rc" -ne 0 ]; then
        head -n 10 <<< "$tar_log" | sed 's/^/  /'
        say "tar не снял каталоги (код $tar_rc)"
        complete=1
    fi
    helper="$(mktemp)"
    sqlite_helper > "$helper"
    sqlite_report="$(as_root python3 "$helper" "$role_dir" "$dest/sqlite" "${dirs[@]}")" || complete=1
    rm -f "$helper"
    [ -z "$sqlite_report" ] \
        || sed 's/^SQLITE_OK=/  база SQLite: /; s/^SQLITE_FAILED=/  БАЗА НЕ СКОПИРОВАНА: /' <<< "$sqlite_report"
    as_root chown -R "$(id -u):$(id -g)" "$dest"
    {
        echo "name=$name"
        echo "board=$board"
        echo "taken_at=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
        echo "checkout=$(git -C "$PROJECT" rev-parse --short=9 HEAD 2> /dev/null || echo unknown)"
        echo "complete=$([ "$complete" -eq 0 ] && echo yes || echo no)"
        printf 'dir=%s\n' "${dirs[@]}"
    } > "$dest/MANIFEST"
    (cd "$dest" && find files.tar sqlite -type f -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS)
    say "$name/$board: $(du -sh "$dest" | cut -f1), файлов с суммами $(wc -l < "$dest/SHA256SUMS"), лежит в $dest"
    if [ "$complete" -ne 0 ]; then
        say "СНИМОК НЕПОЛНЫЙ — полагаться на него нельзя"
        return 1
    fi
}

verify() {
    local dest="$SNAPSHOTS/$1/$2"
    if [ ! -f "$dest/SHA256SUMS" ] || [ ! -f "$dest/MANIFEST" ]; then
        say "снимка $1/$2 нет ($dest)"
        return 1
    fi
    if ! (cd "$dest" && sha256sum --quiet -c SHA256SUMS); then
        say "$1/$2: суммы НЕ сходятся — снимок испорчен"
        return 1
    fi
    if ! grep -qx 'complete=yes' "$dest/MANIFEST"; then
        say "$1/$2: суммы сходятся, но снимок помечен неполным"
        return 1
    fi
    say "$1/$2: суммы сходятся ($(wc -l < "$dest/SHA256SUMS") файлов)," \
        "снят $(sed -n 's/^taken_at=//p' "$dest/MANIFEST")"
}

restore() {
    local name="$1" board="$2" role_dir="$PROJECT/docker/$2" dest="$SNAPSHOTS/$1/$2"
    local running aside directory database target stamp
    verify "$name" "$board" || return 1
    running="$(docker ps -q --filter "label=com.docker.compose.project=$board")" || {
        say "docker не ответил"
        return 1
    }
    if [ -n "$running" ]; then
        say "стек $board работает (контейнеров: $(wc -l <<< "$running")) — данные под ним не меняю." \
            "Сначала снимите стек"
        return 1
    fi
    stamp="$(date -u +%Y%m%dT%H%M%SZ)"
    aside="$dest/replaced-$stamp"
    mkdir -p "$aside" || return 1
    while IFS= read -r directory; do
        if [ -e "$role_dir/$directory" ]; then
            mkdir -p "$aside/$(dirname "$directory")"
            as_root mv "$role_dir/$directory" "$aside/$directory" || { say "не убрал $role_dir/$directory"; return 1; }
        fi
        as_root tar -C "$role_dir" --numeric-owner -xpf "$dest/files.tar" "$directory" \
            || { say "не вернул $directory из снимка; прежний каталог лежит в $aside/$directory"; return 1; }
        say "возвращён $directory"
    done < <(sed -n 's/^dir=//p' "$dest/MANIFEST")
    # База из tar снята при живом писателе: на её место встаёт согласованная копия, хвосты журнала убираются.
    while IFS= read -r database; do
        target="$role_dir/${database#sqlite/}"
        as_root cp --no-preserve=mode,ownership "$dest/$database" "$target" \
            || { say "не вернул базу ${database#sqlite/}"; return 1; }
        as_root rm -f "$target-wal" "$target-shm" "$target-journal"
        say "база SQLite возвращена согласованной копией: ${database#sqlite/}"
    done < <(cd "$dest" && find sqlite -type f | sort)
    say "$name/$board возвращён. Прежние данные не удалены: $aside"
}

list() {
    local manifest dest found=0
    for manifest in "$SNAPSHOTS"/*/*/MANIFEST; do
        [ -f "$manifest" ] || continue
        found=1
        dest="${manifest%/MANIFEST}"
        echo "$(sed -n 's/^name=//p' "$manifest")/$(sed -n 's/^board=//p' "$manifest"):" \
            "снят $(sed -n 's/^taken_at=//p' "$manifest")," \
            "чекаут $(sed -n 's/^checkout=//p' "$manifest")," \
            "полный: $(sed -n 's/^complete=//p' "$manifest")," \
            "$(du -sh "$dest" | cut -f1), каталоги: $(sed -n 's/^dir=//p' "$manifest" | paste -sd' ' -)"
    done
    [ "$found" -eq 1 ] || say "снимков нет ($SNAPSHOTS)"
}

mode="${1:-}"
case "$mode" in
    take | verify | restore)
        [ "$#" -eq 3 ] || usage "$mode: нужны имя и плата"
        check_name "$2"
        check_board "$3"
        "$mode" "$2" "$3"
        ;;
    dirs)
        [ "$#" -eq 2 ] || usage "dirs: нужна плата"
        check_board "$2"
        data_dirs "$PROJECT/docker/$2" "$2"
        ;;
    list)
        [ "$#" -eq 1 ] || usage "list: без параметров"
        list
        ;;
    *) usage "первый аргумент — take, verify, restore, dirs или list" ;;
esac
