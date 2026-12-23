# Калибровка привода и одометрии колёс

**Категория**: Руководства пользователя · **Обновлено**: 2026-12-22 (проверка скорости колёс по тахометру VESC, #6750) ·
**Статус**: Действующее

---

## Где живут числа

| Что | Файл | Значение на 21.12.2026 |
|---|---|---|
| Радиус колеса для `diff_drive_controller` | `docker/main/config/controllers/controller_manager.yaml` → `wheel_radius` | 0,1143 м (9″, замер 23.02.2026) |
| Радиус колеса в модели (URDF, сим) | `src/rob_box_description/urdf/rob_box.xacro` → свойство `wheel_radius` | 0,1143 м — держать равным строке выше |
| Колея для `diff_drive_controller` | `docker/main/config/controllers/controller_manager.yaml` → `wheel_separation` | 0,67 м — эффективная колея скид-стира на развороте (eRPM колёс против ICP на полу, `rotation_axis.py`, 21.12) |
| Пары полюсов, редуктор, потолок оборотов колёс | `src/rob_box_description/urdf/rob_box_ros2_control.xacro` → `poles`, `gear_ratio`, `max_rps`, `max_rps_voltage`, `control_mode` | 30, 2,87742, 8,6 об/с при 41 В, `speed` |
| Откуда одометрия `odom → base_footprint` | `controller_manager.yaml` → `open_loop` (на роботе меняется без правки файла: `DIFF_DRIVE_OPEN_LOOP` в `.env` Main Pi) | `true` — интеграл команды |

Служба `ros2-control` на Main Pi читает только `controller_manager.yaml` (`start_ros2_control.sh`; переключатель
`open_loop` — `docker/main/scripts/ros2_control/render_controller_config.py`). Прежний
конфиг bringup `robot_controller.yaml` (колея 0,380) не читал никто — удалён при уборке Lyrical (#6836).

С режимом `speed` (#6733) колесо от 0,1 м/с идёт по команде с точностью около 1 % (тахометр VESC, 22.12), поэтому
`open_loop: true` даёт одометрию «что заказано ≈ что сделали колёса». Ниже, на 0,03–0,05 м/с, ПЗ и ЛП до `vesc_nexus`
2.5.0 ехали на 6–20 % быстрее команды из-за ложных провалов eRPM (`docs/packages/vesc_nexus/VESC_MCCONF.md`). Что
сделал робот на полу (проскальзывание скид-стира на развороте), видит только ICP — отсюда колея 0,67 вместо
физической 0,50.

---

## Как калибровать сейчас

Скрипты лежат в `docker/main/scripts/rtabmap/` и запускаются в контейнере `rtabmap` на Main Pi. Первый — для робота
на подставке, остальные — на полу, место по докстрингу скрипта. Крутить колёса — только со словом на доске команды, на
полу — ещё со словом Штурмана и при владельце.

0. **Колёса идут с заданной скоростью?** — `wheel_speed_probe.py`, робот на подставке, колёса в воздухе: каждая
   скорость вперёд и назад, скорость каждого колеса по тахометру VESC против команды и `/joint_states`. Сначала это:
   ошибку одного колеса проезд по ICP не покажет. Вокруг корпуса — 0,4 м свободно: ближе сторож близости не даст
   крутить, и ступень не состоится (код 2). Код 0 — все колёса в пределах 5 %:

   ```bash
   docker exec rtabmap /ros_scripts/ros_tool.sh -t 120 python3 /scripts/wheel_speed_probe.py \
       --speeds 0.03,0.05,0.10,0.20 --save /tmp/wheel_speed_probe.json
   ```

1. **Ход и разворот против ICP** — `drive_calibration.py`: на каждой скорости проезд по ICP туда и обратно,
   развороты на угол туда и обратно; считает `ratio` (ICP / команда), годится ли одометрия по eRPM
   (`erpm_over_icp`) и базу колёс на развороте (`wheel_base`):

   ```bash
   docker exec rtabmap /ros_scripts/ros_tool.sh -t 240 python3 /scripts/drive_calibration.py measure \
       --save /tmp/drive_calibration.json
   python3 drive_calibration.py analyze /tmp/drive_calibration.json   # пересчёт записи без ROS
   ```

2. **Ось разворота и колея** — `rotation_axis.py`: где у корпуса ось разворота на месте и отношение курса ICP к
   колёсному; поправленная колея — `wheel_separation / отношение`:

   ```bash
   docker exec rtabmap /ros_scripts/ros_tool.sh -t 120 python3 /scripts/rotation_axis.py measure --drive 0.3 \
       --save /tmp/rotation_axis_03.json
   ```

3. Поправку внести в `controller_manager.yaml` (и `wheel_radius` — в `rob_box.xacro` тоже), PR в `develop`;
   на робот она едет набором через сборку `ros2-control`.

### Критерии

- Колёса на подставке: по тахометру ±5 % от команды на 0,05–0,20 м/с у всех четырёх.
- Ход: `ratio` 0,95–1,05 на 0,05–0,20 м/с.
- Разворот: курс ICP против заказанного — в пределах ±5 %.
- Nav2: цели на полу доезжают без «недокрута» на развороте.

---

## Справочно: формулы драйвера

Скорость колеса из eRPM в `vesc_nexus`: \( \omega_{колеса} = \frac{\mathrm{eRPM}}{60 \cdot p \cdot i} \cdot 2\pi \),
где \( p \) — пары полюсов (`poles` / 2 = 15), \( i \) — `gear_ratio`. По этой же формуле скорость колёс из
журнала CAN считает `scripts/diagnostics/vesc_can_plot.py`.

---

## Связанные документы

- [Итоговое резюме расследования одометрии (2025)](../reports/ODOMETRY_INVESTIGATION_SUMMARY.md) — история
- `docs/runbooks/lyrical-first-trial.md` — первая проба Lyrical на полу (калибровка привода в ней)
- `docs/research/2026-02-28-skid-steer-turning-research.md` — почему колея скид-стира больше физической
