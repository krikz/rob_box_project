# HIL-проверки группы А: одна команда, raw и вердикты кода

Как одним запуском проверить в HIL карточки, у которых фикс уже влит и не хватает только живой проверки:

| Карточка | Что проверяем | Сценарий |
|---|---|---|
| #3789 | честные фразы тулов движения: по ABORTED и у `stop_navigation` («Я и так стою.» / «Останавливаюсь.») | `nav_aborted`, `stop_idle`, `stop_active` |
| #4435, #4456 | после провала или отмены NavigateToPose FollowPath погашен и выход twist_mux = 0 | `nav_aborted`, `stop_active` (вердикт `tool_halt`), `orphan_natural` |
| #4458 | сторож сирот гасит FollowPath, если родительскую цель (NavigateToPose или NavigateThroughPoses) прислал не наш тул | `orphan` |
| #4770 | abort контроллера: FollowPath уже принят, progress checker абортит (`terminate_all`), mux = 0, нет ложного «приехал» | `controller_abort` |
| #4435 | kill клиента без `cancel_goal`; отмена всех целей с хоста сервисом `cancel_goal`. Робот стоит, нет ложного «приехал» | `client_kill`, `host_cancel` |
| #4365 | в движении у препятствия: стоп, писк, «Осторожно!», маячок вместе | `zone` |
| #4470 | умолчание `HIL_GUARD_SOUND=off`: только строка в журнале, стоп и маячок; явно `on`: писк на настоящего робота | `zone` (on), `guard_off` (off) |
| #5160 | «Робот, вперёд на метр»: цель создаёт `move_direction` в `map`, проба только мерит сдвиг | `move_ahead` |

Скрипты лежат в `scripts/hil/checks/`: `run_checks.sh` (оркестр), `probe.py` (rclpy в контейнере gazebo песочницы),
`verdicts.py` (вердикты кода, тесты `tests/unit/scripts/test_hil_checks_verdicts.py`). HIL включает и выключает
`scripts/hil/hil.sh`, а не этот набор.

Метки: **[код]** — по исходникам, **[оценка]** — время прикинуто по таймаутам скрипта, на стенде ещё не мерено.

## 0. Перед запуском

1. Возьми замок стенда сам: `stand.lock` координатора, первое слово — твоё имя (например
   `hil-checks #4365 2026-11-10T09:00:00Z`). Скрипт замок не берёт, он только сверяет первое слово с
   `HIL_CHECKS_OWNER` и отказывает, если стенд чужой.
2. Включи HIL: `scripts/hil/hil.sh on` (робот на кирпичах; звук защиты по умолчанию выключен — `#4470`, `HIL_GUARD_SOUND=on` включает явно).
   Линк песочница ↔ робот `on` проверяет сам до остановки моторов (#5270). Если провод песочницы без несущей, он
   откажет сразу и подскажет запас по Wi-Fi: `HIL_SANDBOX_IP=10.1.1.250 HIL_SANDBOX_IFACE= scripts/hil/hil.sh on`.
   Те же переменные нужны и `run_checks.sh`: он зовёт `hil.sh status`.
   Песочница еле отвечает — посмотри на ней `ps -eo pid,etime,args | grep fstrim`. В ночь на понедельник система чистит диск,
   и 28.12.2026 на диске песочницы это шло больше восьми часов: запись стояла, стенд поднять было нельзя. С того дня
   чистятся только куски от 64 МиБ (`/etc/systemd/system/fstrim.service.d/big-extents.conf`); сколько это займёт, покажет ночь
   на 04.01.2027. Останавливать — `sudo kill -9 <номер>`, и больше ничего: после `systemctl daemon-reload` на стоящем диске
   там остановились службы, а с ними и Wi-Fi, а перезапуск `gdm` закрыл рабочий стол человека. По проводу (`10.1.1.30`)
   песочница при этом отвечала. Просто так её не перезагружай: на ней живут чужие службы (`docker ps`, `litellm`).
3. Деплой должен включать фикс сторожа (#4567). До него контейнер `followpath-watchdog` стоит в `Restarting (126)`,
   и скрипт откажет на предусловиях: так и задумано, сторожа без него не проверить.
4. Вход по ключу на Main Pi, Sound Pi (список ключей плат — [ssh-keys.md](ssh-keys.md)) и на песочницу
   (её `~/.ssh/authorized_keys`). Пароли нельзя.
5. Сценариям `nav_aborted`, `stop_idle` и `stop_active` нужен PyYAML в Python оператора (`$PY`, по умолчанию
   `python`): вердикт читает фразы робота из `phrases/ru.yaml`. Без него скрипт откажет до обращения к роботу и
   назовёт команду установки.

## 1. Запуск

```bash
export MSYS_NO_PATHCONV=1
HIL_CHECKS_OWNER=hil-checks scripts/hil/checks/run_checks.sh            # все сценарии по порядку
HIL_CHECKS_OWNER=hil-checks scripts/hil/checks/run_checks.sh zone orphan   # выборочно
HIL_CHECKS_OWNER=hil-checks scripts/hil/checks/run_cancel_matrix.sh        # матрица отмен, один замок
```

Матрица отмен (`run_cancel_matrix.sh`): `orphan orphan_natural nav_aborted stop_idle stop_active controller_abort client_kill host_cancel`.
Сам берёт `hil.sh on` (замок `/tmp/hil.lock`) и в конце `hil.sh off`. Занятый `stand.lock` или уже включённый HIL — выход 3, `hil.sh on` не вызывается.
`NOT_TRIGGERED` — не PASS. Робот на кирпичах. Живьём ещё не гонял.

Сценарии по умолчанию идут так: `orphan zone guard_off nav_aborted stop_idle stop_active orphan_natural controller_abort client_kill host_cancel move_ahead`.
`orphan_natural` без `ORPHAN_GOAL` пропускается со строкой `NOT_TRIGGERED`: цель зависит от мира.

Переменные (умолчания — в шапке `run_checks.sh`):

| Переменная | Зачем |
|---|---|
| `HIL_CHECKS_OUT` | куда писать raw; по умолчанию `$TMPDIR/hil_checks/<UTC>` |
| `STAND_LOCK` | путь к замку стенда координатора |
| `ABORT_PHRASE` | реплика для ABORTED: точка вне карты, план не строится (по умолчанию x=40, y=40) |
| `STOP_PHRASES` | фразы через `\|`: пробуются по очереди, пока модель не позовёт `stop_navigation`. Фраза — речь человека: без имени тула и без стоп-слов (#5524) |
| `ORPHAN_GOAL` | `x,y,yaw°` в `map` для сценария 3b. Мир `polygon`: подход наискось к проёму 1.2 м с востока на запад, например `0.5,0.0,180` |
| `ORPHAN_LOAD_S` | нагрузить Main Pi на столько секунд (4 пустых цикла под `timeout`), как в 3b при load 10–18 |
| `ORPHAN_GRACE_S` | за сколько секунд sim после провала цели FollowPath должен погаснуть (2.0 = `orphan_timeout_s` 1.5 + такт). После обхода у стен с `HIL_ORPHAN_TIMEOUT_S=600.0` (#4607) сначала вернуть срок: `scripts/hil/hil.sh restart followpath-watchdog` |
| `PROGRESS_ALLOWANCE_S` | боевой `movement_time_allowance` FollowPath (30 с). `controller_abort` его не укорачивает |
| `HOLD_AHEAD_M` | длина свободного отрезка для цели `controller_abort` (1.5 м) |
| `MOVE_AHEAD_PHRASE` | реплика `move_ahead` (по умолчанию «Робот, вперёд на метр.») |
| `MOVE_AHEAD_WAIT_S` | сколько ждать исход `move_direction` (90 с) |

После прогона: `scripts/hil/hil.sh off` и снять свой замок.

## 2. Что делает каждый сценарий [код]

- **Предусловия.** Скрипт сохраняет `hil.sh status`, `docker inspect` нужных контейнеров и часы четырёх машин.
  Отказ с кодом 3 будет, если: замок чужой; HIL выключен; `/controller_manager` в графе не ровно один; контейнер не
  `running`, нездоров или поднялся меньше 15 с назад; часы расходятся больше 5 с. В `clock.txt` строка
  `<хост> <время машины> <до> <после>`: локальные отметки стоят вокруг вызова ssh. Смещение часов машины лежит между
  «время машины минус отметка после» и «время машины минус отметка до»; вердикт пишет этот отрезок (`от -0.1 до
  +1.9 с`). Отказ — когда весь отрезок за порогом. Медленный ssh отрезок удлиняет, но сам отказа не даёт; смещение
  до «5 с плюс оборот ssh» может пройти.
- **`orphan`** (#4458). Проба шлёт цель NavigateToPose в свободную сторону, через 2 с отменяет её и сразу шлёт
  свою цель FollowPath по прямой. По правилу сторожа это «сирота»: последняя NavigateToPose терминальна, а FollowPath
  активен. PASS, если цель кончилась CANCELED не позже `ORPHAN_GRACE_S` с sim, в журнале `followpath-watchdog` есть
  строка с её `goal_id` и через 0.5 с после отмены выход twist_mux = 0. Если сторож не погасил, проба через 10 с
  отменяет цель сама (`FP_SELF_CANCEL`), и это FAIL.
- **`orphan_natural`** (#4435, 3b). Цель `ORPHAN_GOAL` из скрипта, по желанию под нагрузкой. Сироту здесь нельзя
  заказать: если BT сам погасил FollowPath, вердикт будет `NOT_TRIGGERED` («сироты не было»), а не PASS.
- **`controller_abort`** (#4770). Не `nav_aborted`: точка x=40 план не строит, FollowPath не стартует, проверка
  слабая. Проба шлёт NavigateToPose на `HOLD_AHEAD_M` в самом свободном направлении. Когда FollowPath принят,
  держит корпус нулевым Twist на `/cmd_vel_web` (priority 50, выше Nav2 10) до итога. Progress checker
  (`movement_time_allowance` 30 с, параметр не крутим) должен абортить. PASS: в `nav2.log` ровно один
  `Aborting handle` и есть `Failed to make progress`; NavigateToPose и принятый FollowPath — ABORTED не позже
  allowance + grace; через `ORPHAN_GRACE_S` нет активного FollowPath и mux = 0; SUCCEEDED нет. Счётчик — только
  цели FollowPath, которые в этой пробе были ACTIVE. FollowPath не принят или мало места — `NOT_TRIGGERED`, не PASS.
  Второй `Aborting handle` (pending снова дал 30 с) — FAIL: `terminate_all` не сработал.
- **`client_kill`** (#4435). Проба `leave` шлёт цель и выходит без `cancel_goal`, записав `CLIENT_PID` в свой журнал
  `leave.log` (оркестр берёт pid оттуда; до #5483 проба шла через `docker exec -d`, вывода не было, и сценарий
  всегда давал `NOT_TRIGGERED`).
  Оркестр убивает этот pid (`SIGTERM`) и кладёт маркер, слушатель пишет `CLIENT_KILLED` со своим sim.
  PASS: родительская цель после маркера ABORTED или CANCELED, принятый FollowPath погашен, через grace mux = 0,
  SUCCEEDED нет. Нет pid или FollowPath не был ACTIVE — `NOT_TRIGGERED`, не PASS.
  Стенд 11.12.2026 (мир building): сервер действия о смерти клиента не узнаёт, и цель доезжает — вердикт
  `NOT_TRIGGERED` с фактом «робот ехал ещё N с и доехал до цели» (в двух прогонах 7.7 и 8.3 с). Сторож сирот такую
  цель не гасит: у FollowPath живой родитель NavigateToPose, сиротой он не стал. Это известное поведение, а не
  срабатывание защиты и не её отказ. Решение владельца 11.12.2026: такую поездку не останавливать, пусть доезжает
  (`docs/shifu-decisions.md`, «Поездка, заказчик которой пропал, доезжает до цели»).
- **`host_cancel`** (#4435). Та же цель, затем из контейнера gazebo
  `ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal '{}'` (все цели, нулевой
  GoalInfo — не наш тул; команды `ros2 action cancel` в Humble нет, #5483). Маркер `HOST_CANCEL` кладётся до вызова.
  Ответ сервиса и код возврата — в `cancel.txt`. PASS по тем же правилам. FollowPath не принят — `NOT_TRIGGERED`.
  Цель после отмены дошла до SUCCEEDED — FAIL: отмена с хоста обязана останавливать.
  В обоих сценариях SUCCEEDED считается только у целей FollowPath, которые в этой пробе были ACTIVE: тема статуса
  действия хранит все цели с запуска сервера, слушатель на старте печатает их разом, и «приехал» прошлой цели в
  зачёт не идёт (до #5483 он делал FAIL из честной отмены).
- **`zone`** (#4365, #4470 on). Сначала `proximity-guard` пересоздаётся с явным `HIL_GUARD_SOUND=on` (умолчание HIL —
  off). Проба поворачивается по правде Gazebo к ближайшему препятствию (до 3.5 м) и едет на него телеопом
  `/cmd_vel_web` 0.1 м/с. После `EM_ON` она толкает ещё 4 с. PASS для #4365: защита вошла в `stop`, робот за
  удержание сдвинулся не больше 3 см, на Sound Pi есть частый писк не позже 2 с после стопа и «Осторожно!» не позже
  6 с, а на Main Pi пойман хотя бы один запрос маячка. Имена писка, маячка и фразы — из `rob_box_teleop/proximity.py`
  (`ALARMS`). В конце защита возвращается в `off`.
- **`guard_off`** (#4470 off). Проба отъезжает назад. `proximity-guard` с `HIL_GUARD_SOUND=off` (умолчание HIL),
  тот же наезд. PASS: стоп есть, маячок есть, писка и фразы на Sound Pi нет, в журнале защиты есть строка
  «HIL: зона stop, на настоящий робот не уходит».
- **`move_ahead`** (#5160). До реплики оркестр снимает сырьё и спрашивает
  `scripts/hil/checks/isolation.py` (не `hil.sh status`: тот ходит на все Pi).
  Код пускает цель только если сразу четыре факта: `docker inspect` боевого
  `ros2-control` не `running`, в графе ровно один `/controller_manager` (сторож
  `python3 -m rob_box_sim.hil count` внутри gazebo), контейнер `{HIL_SIM_PREFIX}-gazebo`
  `running`, командных кадров VESC нет (`commands: 0` в `/tmp/hil/can_speed.json` на
  Main Pi; файл уже должен лежать, его пишет `scripts/hil/speed/can_watch.py`,
  предохранитель candump не запускает). Нет сырья или факт нарушен — строка
  `ISOLATION REFUSE` и выход 2, `inject` не вызывается. Реплика `MOVE_AHEAD_PHRASE`
  («Робот, вперёд на метр.») уходит в диалог
  (`scripts/robot_dev/inject.sh`). Цель создаёт тул `move_direction`, проба в режиме `watch` только пишет
  `TRACK` правды Gazebo и своей цели не шлёт. PASS: в `voice.log` есть «Отправлен запрос …: move_direction»,
  «✅ Инструмент move_direction выполнен успешно» и строка `[navigate_to_pose] цель: frame_id=map`; сдвиг
  первого и последнего `TRACK` в [0.70, 1.30] м — цель ± `xy_goal_tolerance` 0.25 ± 0.05 на локализацию (Nav2
  останавливает робота на границе допуска: живой прогон 07.12 дал 0.759 м); в `probe.log` нет `NAV_SENT`. Тул не вызвался —
  `NOT_TRIGGERED`, не PASS. Пустые логи — `NO_DATA`. Живьём ещё не гонял: робот заморожен.
- **`nav_aborted`** (#3789, #4435). Реплика `ABORT_PHRASE` уходит в диалог (`scripts/robot_dev/inject.sh`), проба
  слушает статусы. PASS: тул навигации вернул ABORTED, а `tts_node` сказал фразу ключа `motion.rejected.aborted`
  или `motion.not_reached.aborted` из `phrases/ru.yaml`. Если в окне есть «Приехал», это FAIL. Если исход не ABORTED
  (таймаут, модель выбрала другой тул), вердикт `NOT_TRIGGERED`. Вердикт `tool_halt`: через `ORPHAN_GRACE_S` после
  провала цели FollowPath не активен и mux = 0.
- **`stop_idle` / `stop_active`** (#3789). Стоп-слова уходят в Tier-1 `stop_all`, и тул так не позвать, поэтому
  фразы — «отмени навигацию» и подобные. PASS: вызван `stop_navigation` и сказано «Я и так стою.» (`motion.stop.idle`),
  а во время поездки из скрипта «Останавливаюсь.» (`motion.stop.confirmed`) с итогом цели CANCELED. Если модель не
  позвала тул ни на одну фразу, это `NOT_TRIGGERED`, а не PASS.

## 3. Сколько длится [оценка]

Предусловия ~0.5 мин, `orphan` ~1 мин, `zone` ~1.5 мин, `guard_off` ~3–4 мин (пересоздание защиты ×2),
`nav_aborted` до 4.5 мин (ждёт исход тула до 180 с), `move_ahead` до ~2 мин (ждёт исход тула до 90 с), `stop_idle` до 2 мин, `stop_active` до 2.5 мин,
`orphan_natural` до 4 мин, `controller_abort` ~1 мин (30 с allowance + запас, на стенде ещё не мерено).
Всего ~16–21 мин, плюс `hil.sh on/off` 2–3 мин каждый. На стенде ещё не мерено.

## 4. Что приложить в карточку

Каталог `HIL_CHECKS_OUT`:

```
verdicts.txt                       строки VERDICT <карточка> <сценарий> <статус>: <факты> — по одной на вердикт
preflight/{hil_status,inspect,clock,stand_lock}.txt
orphan/{probe.log,watchdog.log,nav2.log}
controller_abort/{probe.log,nav2.log,watchdog.log}
zone/{probe.log,guard.log,voice.log,expr.log,env.txt}          guard_off/ — то же + recreate_*.txt
nav_aborted/{probe.log,voice.log,nav2.log,inject.txt}          stop_*/{voice.log,inject.txt[,probe.log]}
move_ahead/{hil_status.txt,inspect.txt,can_watch.json,probe.log,voice.log,nav2.log,inject.txt}
```

В комментарий к карточке: строку `VERDICT` из `verdicts.txt`, `git rev-parse HEAD` и тег образа с робота,
выдержки из raw по фактам вердикта (строки `tts_node`, `followpath_watchdog`, `proximity_guard`, `NAV_STATUS`/`MUX`
пробы) и CAN-проверку, что на VESC за окно HIL нет команд, как в прошлых прогонах (#4365). Закрывать карточку можно
только по PASS. `NOT_TRIGGERED` значит «не проверено»: так и пиши.

## 5. Ограничения [код]

- Время пробы — часы песочницы, время логов — часы Pi. Сдвиг больше 5 с отсекают предусловия, окна вердиктов
  берут запас в 1–6 с.
- Маячок ловит `ros2 topic echo /voice/expression/request` внутри контейнера `proximity-guard`: это запрос
  на мигалку, а не снимок лица на Vision Pi.
- `zone` и `orphan` выбирают направление по скану, мир им не важен. В мире Depot нет collision у стен: физика
  не остановит, остановить может только защита. Для `zone` это даже строже.
- Выбор тула в `nav_aborted`, `stop_*` и `move_ahead` делает модель, поэтому `NOT_TRIGGERED` здесь честный исход, а не сбой скрипта.
