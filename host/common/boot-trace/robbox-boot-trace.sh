#!/usr/bin/env bash
# ============================================================================
# robbox-boot-trace — первые минуты загрузки платы в числах: давление по диску, счётчики SD-карты, питание (#4533).
#
# Зачем. Vision Pi после пропажи питания поднимается 2–7 минут против 41 с после `reboot`, и медленно уже в
# initramfs: корень монтируется на 23-й секунде против 4-й (журнал 21.12.2026). Журнал systemd говорит, КОГДА
# что стартовало, но не говорит, ЧЕМ занят диск и не проседает ли питание. Эта служба пишет это раз в секунду
# с самого раннего старта systemd до --seconds (600) секунд работы, потом кладёт файл рядом с журналами.
#
# Что пишется (CSV, строка в секунду):
#   uptime_s                       секунды от старта ядра (/proc/uptime)
#   io_some_us, io_full_us         /proc/pressure/io, total — микросекунды, когда задачи ждали диск
#   cpu_some_us                    /proc/pressure/cpu, total
#   rd_ios, rd_sectors, rd_ms      /proc/diskstats карты (mmcblk0): чтения, секторы, мс в чтении
#   wr_ios, wr_sectors, wr_ms      то же для записи
#   in_flight, io_ms               запросов в работе сейчас; мс, когда карта была занята
#   cpu_khz, temp_mc               частота ЦП 0, температура (тысячные °C)
#   throttled, core_volts          `vcgencmd get_throttled` и `measure_volts core` — просадка питания и троттлинг
# Разности соседних строк дают скорость: 512-байтные секторы в секунду, долю занятости карты, ожидание диска.
#
# Куда. Пока идёт запись — /run/robbox-boot-trace.csv (tmpfs есть с первой секунды systemd, корень ещё может
# быть только для чтения). В конце — /var/log/robbox/boot-trace/<время UTC>_<boot_id>.csv; хранятся последние
# 20 файлов. Если служба запущена не при загрузке (uptime уже больше срока) — одна строка и выход.
#
# Нагрузка: несколько чтений /proc и /sys и два вызова vcgencmd в секунду, приоритет nice 10 и класс idle
# по диску (юнит robbox-boot-trace.service). Отказы чтения дают пустые поля, а не выход: служба загрузку
# не держит и не роняет.
#
# Переменные (для тестов): ROBBOX_BOOT_TRACE_SECONDS, _PERIOD, _PROC, _SYS, _RUN, _DIR, _KEEP, _DISK, _VCGENCMD.
# Установка: scripts/deploy/sync_host_files.sh кладёт скрипт в /usr/local/sbin/robbox-boot-trace.
# ============================================================================

set -u

total="${ROBBOX_BOOT_TRACE_SECONDS:-600}"
period="${ROBBOX_BOOT_TRACE_PERIOD:-1}"
proc="${ROBBOX_BOOT_TRACE_PROC:-/proc}"
sys="${ROBBOX_BOOT_TRACE_SYS:-/sys}"
run_dir="${ROBBOX_BOOT_TRACE_RUN:-/run}"
out_dir="${ROBBOX_BOOT_TRACE_DIR:-/var/log/robbox/boot-trace}"
keep="${ROBBOX_BOOT_TRACE_KEEP:-20}"
disk="${ROBBOX_BOOT_TRACE_DISK:-mmcblk0}"
vcgencmd="${ROBBOX_BOOT_TRACE_VCGENCMD:-vcgencmd}"

work="$run_dir/robbox-boot-trace.csv"

uptime_s() { awk '{print $1}' "$proc/uptime" 2> /dev/null; }

# total=… из строки «some …» или «full …» файла давления; нет файла — пусто.
pressure_total() {
    awk -v kind="$2" '$1 == kind { for (i = 2; i <= NF; i++) if ($i ~ /^total=/) { sub(/^total=/, "", $i); print $i } }' \
        "$proc/pressure/$1" 2> /dev/null
}

# Восемь полей карты из /proc/diskstats через запятую; нет карты — восемь пустых.
disk_fields() {
    awk -v name="$disk" '$3 == name { printf "%s,%s,%s,%s,%s,%s,%s,%s", $4, $6, $7, $8, $10, $11, $12, $13; found = 1 }
        END { if (!found) printf ",,,,,,," }' "$proc/diskstats" 2> /dev/null || printf ',,,,,,,'
}

vc() { "$vcgencmd" "$@" 2> /dev/null | sed -n 's/^[a-z_]*=//p' | head -n 1; }

sample() {
    printf '%s,%s,%s,%s,%s,%s,%s,%s,%s\n' \
        "$(uptime_s)" \
        "$(pressure_total io some)" "$(pressure_total io full)" "$(pressure_total cpu some)" \
        "$(disk_fields)" \
        "$(cat "$sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq" 2> /dev/null)" \
        "$(cat "$sys/class/thermal/thermal_zone0/temp" 2> /dev/null)" \
        "$(vc get_throttled)" "$(vc measure_volts core)"
}

mkdir -p "$run_dir"
echo "uptime_s,io_some_us,io_full_us,cpu_some_us,rd_ios,rd_sectors,rd_ms,wr_ios,wr_sectors,wr_ms,in_flight,io_ms,cpu_khz,temp_mc,throttled,core_volts" > "$work"

# Срок — по времени работы ядра, а не по числу строк: служба стартует на разной секунде загрузки.
while :; do
    line="$(sample)"
    printf '%s\n' "$line" >> "$work"
    now="${line%%,*}"
    if [ -z "$now" ] || awk -v now="$now" -v total="$total" 'BEGIN { exit !(now >= total) }'; then
        break
    fi
    sleep "$period"
done

boot_id="$(cat "$proc/sys/kernel/random/boot_id" 2> /dev/null || echo unknown)"
mkdir -p "$out_dir" || exit 0
final="$out_dir/$(date -u +%Y%m%dT%H%M%SZ)_${boot_id}.csv"
cp "$work" "$final" && rm -f "$work"
# Последние $keep файлов; имена начинаются со времени UTC, так что порядок имён — порядок записей.
find "$out_dir" -maxdepth 1 -name '*.csv' -printf '%f\n' | sort | head -n "-$keep" | while read -r old; do
    rm -f "$out_dir/$old"
done
exit 0
