#!/bin/bash
# Краткая справка по скриптам мониторинга питания

cat << 'EOF'
╔═══════════════════════════════════════════════════════════════╗
║         СКРИПТЫ МОНИТОРИНГА ПИТАНИЯ RASPBERRY PI             ║
╚═══════════════════════════════════════════════════════════════╝

📋 ДОСТУПНЫЕ СКРИПТЫ:

1️⃣  check_power_status.sh
   Полная проверка состояния системы
   
   Использование:
   ./scripts/diagnostics/power/check_power_status.sh
   
   Показывает: режим питания, троттлинг, температуру, USB,
                память, диск, сеть

─────────────────────────────────────────────────────────────────

2️⃣  check_usb_devices.sh
   Детальный анализ USB устройств
   
   Использование:
   ./scripts/diagnostics/power/check_usb_devices.sh
   
   Показывает: топологию USB, энергопотребление каждого
                устройства, специфичные устройства (OAK-D,
                LSLIDAR)

─────────────────────────────────────────────────────────────────

3️⃣  monitor_power_live.sh
   Мониторинг в реальном времени с автообновлением
   
   Использование:
   ./scripts/diagnostics/power/monitor_power_live.sh [интервал_сек]
   
   Примеры:
   ./scripts/diagnostics/power/monitor_power_live.sh        # каждые 2 сек
   ./scripts/diagnostics/power/monitor_power_live.sh 5      # каждые 5 сек
   
   Выход: Ctrl+C

═══════════════════════════════════════════════════════════════════

🔧 БЫСТРЫЕ КОМАНДЫ:

Проверка троттлинга:
  vcgencmd get_throttled

Проверка напряжения:
  vcgencmd measure_volts

Проверка температуры:
  vcgencmd measure_temp

Проверка USB лимита:
  vcgencmd get_config usb_max_current_enable

Список USB устройств:
  lsusb

═══════════════════════════════════════════════════════════════════

📚 ПОЛНАЯ ДОКУМЕНТАЦИЯ:

• POWER_MANAGEMENT.md - Управление питанием RPi5
  Режимы питания, решения проблем, рекомендации для роботов

• POWER_MONITORING_SCRIPTS.md - Руководство по скриптам
  Сценарии использования, интерпретация результатов

═══════════════════════════════════════════════════════════════════

⚙️  НАСТРОЙКА ПИТАНИЯ:

Включить полный USB ток (если питание позволяет):
  sudo nano /boot/firmware/config.txt
  Добавить: usb_max_current_enable=1

Настроить EEPROM для питания через GPIO:
  sudo rpi-eeprom-config --edit
  Добавить: PSU_MAX_CURRENT=5000

═══════════════════════════════════════════════════════════════════

🚨 РАСШИФРОВКА ТРОТТЛИНГА:

0x0      - Всё в порядке ✅
0x1      - Undervoltage detected (< 4.63V) 🔴
0x2      - ARM frequency capped 🟡
0x4      - Currently throttled 🔴
0x8      - Soft temperature limit 🟡
0x10000+ - Проблемы были в прошлом 🟠

═══════════════════════════════════════════════════════════════════

📞 УДАЛЕННЫЙ МОНИТОРИНГ:

Main Pi (10.1.1.20):
  ssh ros2@10.1.1.20 '/home/ros2/rob_box_project/scripts/diagnostics/power/check_power_status.sh'

Vision Pi (10.1.1.21):
  ssh ros2@10.1.1.21 '/home/ros2/rob_box_project/scripts/diagnostics/power/check_usb_devices.sh'

Непрерывный мониторинг:
  watch -n 5 "ssh ros2@10.1.1.20 '/home/ros2/rob_box_project/scripts/diagnostics/power/check_power_status.sh'"

═══════════════════════════════════════════════════════════════════
EOF
