# 📦 Документация ROS 2 пакетов

Документация пакетов проекта Rob Box.

## 🎤 Слух и голос — rob_box_voice

Узлы, выбор распознавателя и голоса, как добавить новый голос — [**README.md**](../../src/rob_box_voice/README.md).

Рядом:
- [**SOUND_EFFECTS_QUICKSTART.md**](SOUND_EFFECTS_QUICKSTART.md) - Быстрый старт со звуками
- [**SOUND_EFFECTS_INTEGRATION.md**](SOUND_EFFECTS_INTEGRATION.md) - Интеграция звуковых эффектов
- [**MAPPING_COMMANDS.md**](MAPPING_COMMANDS.md) - Голосовые команды картографии
- [**MAPPING_COMMANDS_SUMMARY.md**](MAPPING_COMMANDS_SUMMARY.md) - Краткое резюме команд
- [**MAPPING_COMMANDS_TESTING.md**](MAPPING_COMMANDS_TESTING.md) - Тестирование команд

## 🎨 Animations - rob_box_animations

**Полная документация:** [`src/rob_box_animations/docs/`](../../src/rob_box_animations/docs/)

Система LED анимаций для WS2812B матриц.

### Основные документы:
- [**README.md**](../../src/rob_box_animations/README.md) - Обзор пакета
- [**ANIMATIONS.md**](../../src/rob_box_animations/docs/ANIMATIONS.md) - Полная документация системы
- **AUDIO_REACTIVE.md** - Аудио-реактивные анимации; файл удалён 20.10.2026 (#3714)

## 🚀 Системные пакеты

### rob_box_bringup
Запуск системы, launch файлы.

**Документация:** [`src/rob_box_bringup/`](../../src/rob_box_bringup/)

### rob_box_description
URDF модель робота, Gazebo симуляция.

**Документация:** [`src/rob_box_description/`](../../src/rob_box_description/)

## 🔌 Интеграционные пакеты

### vesc_nexus
Интеграция VESC моторных контроллеров.

**Документация:** [github.com/krikz/vesc_nexus](https://github.com/krikz/vesc_nexus)

### robot_sensor_hub_msg
ROS 2 сообщения для ESP32 сенсорного хаба.

**Документация:** [`src/robot_sensor_hub_msg/README.md`](../../src/robot_sensor_hub_msg/README.md)

### ros2leds
Драйвер WS2812B LED лент.

**Документация:** [github.com/krikz/ros2leds](https://github.com/krikz/ros2leds)

### led_matrix_driver
Драйвер LED матриц для отображения анимаций.

**Документация:** [`src/ros2leds/`](../../src/ros2leds/)

## 📝 Правила документации пакетов

Каждый ROS 2 пакет должен содержать:

1. **README.md** в корне пакета:
   - Назначение и функциональность
   - Зависимости
   - Описание нод (topics, services, parameters)
   - Примеры использования

2. **docs/** директория (опционально):
   - Детальная документация
   - Диаграммы архитектуры
   - Руководства по разработке
   - Фазы реализации (для больших фич)

3. **package.xml** с корректными метаданными

4. **.rosdoc2.yaml** (опционально) для автогенерации документации

## 🔗 Связанные документы

- [Архитектура системы](../architecture/SYSTEM_OVERVIEW.md)
- [Руководства по настройке](../guides/)

---

**Навигация:** [← Назад в docs/](../README.md)
