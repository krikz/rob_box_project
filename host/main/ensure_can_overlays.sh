#!/bin/bash
# ensure_can_overlays.sh — оверлеи Device Tree для CAN-шилда Main Pi (2 × MCP2515 по SPI) в config.txt (#5369).
#
# Использование:
#   sudo bash ensure_can_overlays.sh [путь к config.txt]
#   Без параметра: /boot/firmware/config.txt, затем /boot/config.txt.
#
# Скрипт дописывает только недостающие строки. Он пишет их в секцию [all] в конце файла.
# Строки он не удаляет и не меняет. Перед записью он кладёт копию <файл>.bak-robbox-can, если её ещё нет.
#
# Код выхода:
#   0  — все строки уже на месте, файл не тронут;
#   10 — строки дописаны; интерфейсы can0 и can1 появятся после перезагрузки платы;
#   2  — файла нет, в него нельзя писать, либо оверлей mcp2515 уже записан иначе: с другими параметрами
#        или под фильтром платы ([pi5], [pi4], [cm4]…). Файл не тронут, решает человек.
#
# Строки сняты с работающего Main Pi 10.12.2026 (Raspberry Pi 5, Ubuntu 25.04, /boot/firmware/config.txt).
# Порядок строк сохранён. В образе Ubuntu Server для Raspberry Pi строка dtparam=spi=on уже есть (замер на
# Vision Pi и Sound Pi, Ubuntu 24.04): на чистой карте дописываются три строки dtoverlay.
# Файла оверлея spi-bcm2835-overlay в /boot/firmware/overlays нет ни на Ubuntu 25.04, ни на 24.04, и в журнале
# загрузчика Main Pi (`vclog --msg`) загружены только mcp2515-can1 и mcp2515-can0. Четвёртая строка оставлена,
# чтобы файл новой карты совпадал с файлом работающей платы; нужна ли она, замера нет.
set -euo pipefail

REQUIRED_LINES=(
    "dtparam=spi=on"
    "dtoverlay=mcp2515-can1,oscillator=16000000,interrupt=25"
    "dtoverlay=mcp2515-can0,oscillator=16000000,interrupt=23"
    "dtoverlay=spi-bcm2835-overlay"
)

config="${1:-}"
if [ -z "$config" ]; then
    config="/boot/firmware/config.txt"
    [ -f "$config" ] || config="/boot/config.txt"
fi
if [ ! -f "$config" ]; then
    echo "ensure_can_overlays: файла $config нет" >&2
    exit 2
fi

# Разбор config.txt. Заголовок [all] снимает все фильтры; любой другой заголовок в скобках — фильтр платы или режима.
#   config_lines all       — строки, которые действуют на любой плате: до первого фильтра и под [all];
#   config_lines filtered  — строки под фильтром, в виде «[фильтр] строка».
# Комментарии, пустые строки, пробелы по краям и \r в конце строки убраны.
config_lines() {
    awk -v want="$1" '
        { sub(/\r$/, ""); gsub(/^[ \t]+|[ \t]+$/, "") }
        /^\[/ { section = ($0 == "[all]") ? "" : $0; next }
        /^#/ || /^$/ { next }
        want == "all" && section == "" { print }
        want == "filtered" && section != "" { print section " " $0 }
    ' "$config"
}

effective="$(config_lines all)"
filtered="$(config_lines filtered)"

# Оверлей под фильтром: скрипт не знает, действует ли фильтр на этой плате. Вторая запись того же
# контроллера под [all] дала бы два описания одного устройства.
under_filter="$(printf '%s\n' "$filtered" | grep -E '^\[[^]]*\] dtoverlay=mcp2515-can[01](,|$)' || true)"
if [ -n "$under_filter" ]; then
    {
        echo "ensure_can_overlays: в $config оверлей mcp2515 записан под фильтром платы:"
        printf '%s\n' "$under_filter" | sed 's/^/  /'
        echo "Файл не тронут. Перенесите строку под [all] или удалите её. Затем запустите скрипт снова."
    } >&2
    exit 2
fi

# Оверлей того же контроллера с другими параметрами.
for name in mcp2515-can0 mcp2515-can1; do
    wanted=""
    for line in "${REQUIRED_LINES[@]}"; do
        case "$line" in "dtoverlay=${name},"*) wanted="$line" ;; esac
    done
    other="$(printf '%s\n' "$effective" | grep -E "^dtoverlay=${name}(,|\$)" | grep -vxF -- "$wanted" || true)"
    if [ -n "$other" ]; then
        {
            echo "ensure_can_overlays: в $config уже есть другая строка для ${name}:"
            printf '%s\n' "$other" | sed 's/^/  есть:   /'
            echo "  нужна:  $wanted"
            echo "Файл не тронут. Оставьте одну строку и запустите скрипт снова."
        } >&2
        exit 2
    fi
done

missing=()
for line in "${REQUIRED_LINES[@]}"; do
    # Here-string, а не `printf … | grep -q`: под pipefail найденная строка изредка считалась бы отсутствующей
    # (grep уже вышел, printf ловит SIGPIPE), и оверлей записался бы в файл второй раз.
    if ! grep -qxF -- "$line" <<<"$effective"; then
        missing+=("$line")
    fi
done

if [ "${#missing[@]}" -eq 0 ]; then
    echo "ensure_can_overlays: оверлеи CAN уже записаны в $config"
    exit 0
fi

if [ ! -w "$config" ]; then
    echo "ensure_can_overlays: нет права записи в $config — запустите скрипт через sudo" >&2
    exit 2
fi

backup="${config}.bak-robbox-can"
if [ ! -e "$backup" ]; then
    # /boot/firmware — FAT: владельца и права файла он не хранит, поэтому запасной вызов без -p.
    cp -p "$config" "$backup" 2> /dev/null || cp "$config" "$backup"
fi

# Файл может кончаться без перевода строки: тогда первая дописанная строка склеилась бы с последней.
ends_with_newline=1
[ -z "$(tail -c 1 "$config")" ] || ends_with_newline=0

# В config.txt пишется только ASCII: загрузчик читает файл до ядра, с кириллицей в нём замеров нет.
{
    [ "$ends_with_newline" -eq 1 ] || echo ""
    echo ""
    echo "[all]"
    echo "# ROBBOX Main Pi: CAN shield, 2 x MCP2515 on SPI (host/main/ensure_can_overlays.sh)"
    for line in "${missing[@]}"; do
        if [ "$line" = "dtparam=spi=on" ]; then
            # Параметр после строки dtoverlay загрузчик сначала ищет в этом оверлее. Пустой dtoverlay=
            # закрывает предыдущий оверлей (документация Raspberry Pi, «Device Trees, overlays, and parameters»).
            echo "# Empty dtoverlay= ends the previous overlay scope: spi=on then goes to the base device tree"
            echo "dtoverlay="
        fi
        echo "$line"
    done
} >> "$config"

echo "ensure_can_overlays: в $config дописано строк: ${#missing[@]} (копия прежнего файла — $backup)"
printf '  %s\n' "${missing[@]}"
echo "ensure_can_overlays: перезагрузите плату — can0 и can1 появятся после перезагрузки"
exit 10
