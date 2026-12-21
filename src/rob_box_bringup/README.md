# rob_box_bringup

Launch-пакет для визуализации модели Rob Box в RViz на машине разработчика.

## Описание

Пакет содержит launch-файлы для запуска различных конфигураций системы Rob Box вне Docker (например, для разработки, RViz-визуализации или тестирования компонентов). В production среде компоненты запускаются через Docker Compose (`docker/main/`, `docker/vision/`).

## Launch-файлы

| Файл | Назначение | Ключевые параметры |
|------|-----------|-------------------|
| `display.launch.py` | RViz + robot_state_publisher для визуализации URDF | `gui` (bool), `rviz` (bool) |
| `display_simple.launch.py` | Упрощённая визуализация без joint_state_publisher GUI | — |

## Запуск

```bash
# Визуализация URDF в RViz (bare metal / dev machine)
ros2 launch rob_box_bringup display.launch.py

# Упрощённая визуализация
ros2 launch rob_box_bringup display_simple.launch.py

# Production: используйте Docker Compose вместо launch-файлов
cd docker/main && docker compose up -d
```

## Примечание

В production-среде эти launch-файлы **не используются напрямую**. Каждый Docker-контейнер запускает соответствующие ноды через собственные entrypoint-скрипты. Launch-файлы предназначены для:

- Разработки и тестирования на dev-машине
- RViz-визуализации модели робота
- Bare metal запуска для отладки компонентов

Управление колёсами (ros2_control + VESC) отсюда не запускается: служба `ros2-control` на Main Pi берёт
`docker/main/config/controllers/controller_manager.yaml`. Прежние `rob_box_control.launch.py` и
`complete_system.launch.py` не работали (несуществующий конфиг и пакет) и удалены при уборке Lyrical.

## Зависимости

- `rob_box_description` — URDF-модель робота
- `robot_state_publisher`, `joint_state_publisher(_gui)`, `rviz2`, `xacro`
