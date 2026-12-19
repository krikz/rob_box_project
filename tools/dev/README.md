# tools/dev — утилиты разработки

До 05.11.2026 каталог назывался `local_test/` (перенесён по ADR-0166).

## Что здесь

| Файл | Что делает | Где запускать |
|---|---|---|
| `quest_smoke.sh`, `quest_smoke_lib.py`, `test_quest_smoke_lib.py` | проба консоли Quest | машина разработчика, katana |
| `test_quest_caddyfile.py` | контракт Caddyfile консоли (гоняет CI) | CI |
| `_dev_fake_quest.py` | поддельный шлем для проб консоли | машина разработчика |
| `move_test.py`, `calibrate_odometry.py`, `send_waypoint_forward.py` | движение и одометрия (скилл `motor-testing`) | контейнер ROS на Main Pi |
| `visualize_apriltag.py`, `visualize_apriltag_v2.py`, `depth_viewer_rt.py` | просмотр меток и глубины | там, где есть ROS 2 и граф робота |
| `auto_test.sh`, `quick_test.sh`, `fake_lidar_publisher.py`, `test_rtabmap_2d_lidar.launch.py` | локальные пробы RTAB-Map без робота | машина с ROS 2 |
| `rob_box.rviz`, `rob_box_fpv.rviz` | конфиги RViz2 | там, где есть ROS 2 и граф робота |

## Почему здесь больше нет конфигов Zenoh для ноутбука

Раньше ноутбук разработчика стоял в Wi-Fi робота и подключался к роутерам Zenoh плат напрямую. Для этого были
`zenoh_*.json5`, `start_zenoh.sh`, обёртки RViz, камеры и меток, джойстик с ПК (`scripts/utils/`) и скилл
`zenoh-dev-setup`. С 10.12.2026 машины разработки стоят в сети площадки, между ними и платами — NAT роутера робота.
Эти файлы смотрели на адреса сети робота и не работали. Решение владельца 15.12.2026 — убрать (#5411, вариант В).

## Как смотреть темы робота сейчас

1. Войдите на плату по ssh (адреса и пробросы — `scripts/ci/board_ssh_targets.sh`).
2. Выполните команду ROS в работающем контейнере через `ros_tool.sh`:

```bash
docker exec twist-mux /ros_scripts/ros_tool.sh ros2 topic list
docker exec twist-mux /ros_scripts/ros_tool.sh -t 9 ros2 topic hz /odom
```

Почему именно так и сколько памяти нужно контейнеру — в шапке `docker/common/scripts/ros_tool.sh`.
Видео, лидар и карту оператор видит на капитанском мостике (консоль площадки, ADR-0178).
