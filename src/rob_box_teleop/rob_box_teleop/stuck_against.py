"""Отказ прогресса «упёрся в препятствие» (#5003). Решение — код, не лог.

Внешний recovery NavigateToPose (ClearThenEscape, #5000) тикается только на
FAILURE ветки, а она падает лишь после двух подряд отказов FollowPath.
``SimpleProgressChecker`` (Humble и Nav2 1.5.4) считает прогрессом любое смещение центра
больше ``required_movement_radius`` (0.08 м) за ``movement_time_allowance``
(30 с). У стены DWB даёт это смещение вдоль стены, а упёртый нос при
ненулевой команде центр почти не двигает — до внешнего цикла не доходит
(Gate 2 21.11: «Running backup» = 0, таймаут 200 с).

Здесь отдельный признак, не замена радиуса. Отказ засчитывается, когда за
короткое окно одновременно:

* в окне была ненулевая команда (twist выше порога дольше
  ``cmd_hold``). Ноль прямо сейчас не снимает признак: DWB при полном
  блоке бросает ``NoLegalTrajectoriesException`` и ничего не публикует,
  а ``controller_server`` в ``catch`` пишет нулевой twist на время
  ``failure_tolerance`` (0.3 с) и потом сам абортит. Если требовать
  команду на этом тике, лобовой упор не засчитается;
* центр сместился меньше радиуса прогресса и размах курса меньше порога поворота (#5512): корпус,
  который крутится на месте, не упёрт;
* по курсу последней ненулевой команды в локальной costmap препятствие
  (lethal/inscribed) ближе порога стопа защиты в коридоре хода
  (``stop_m``). Касание борта (``side_stop_m``, 0.08 м) тут молчит:
  защита останавливает корпус на 0.20 м, и полоса 0.08 м перед носом
  пуста (HIL 22.11: команда была, смещения нет, отказ не ставился).

Движение вдоль стены (Δy ≈ +0.85 м за то же окно) радиус превышает — отказ
не засчитывается, даже если сбоку стена.

Поворот на месте — тоже движение (#5512). Стенд HIL 12.12.2026: финальный подъезд
(`yaw_at_goal`, вход twist_mux выше Nav2) доворачивал корпус на месте в 0.25–0.45 м от
стены коридора, контроллер под его полом продолжал считать команды, и признак сходился:
команда «держится», центр на месте, полоса перед носом в inscribed-клетках у стены.
Два срыва FollowPath на 30 коротких целей; после пересчёта пути обе цели достигнуты,
но подъезд каждый раз снимался одним нулём. Так же устроен штатный доворот DWB у цели
(`RotateToGoal`). Упёртый корпус не крутится: защита держит стоп и на повороте.

Запертый разворот на месте (#5551) — второй признак, со своим окном. Курса хода у него нет: в окне
допуска цели DWB хода не командует, а разворот у стены не проходит по габариту — углы корпуса заметают
препятствие. В журнале DWB это две строки на такт: «0.95: RotateToGoal/Nonrotation command near goal» и
«0.05: ObstacleFootprint/Trajectory Hits Obstacle». Законным остаётся разве что наименьший образец
поворота, 0.6 / 21 = 0.029 рад/с при 22 образцах (#5971; при 40 было 0.6 / 39 = 0.015): это ниже порога команды, и
первый признак молчит. Стенд HIL
12.12.2026, робот носом в 0.08 м от стены коридора, до курса цели 102°: контроллер выдавал то
наименьший образец, то ноль («No valid trajectories», 162 такта за две попытки), то такты по 0.6 рад/с,
которые держала стопом защита. Штатная проверка сорвала FollowPath через 30.1 с; повтор простоял ещё
27.6 с до «Controller patience exceeded» (0.3 с подряд без траектории), и только тогда `BackUp` отвёл
корпус — после него цель взята за 2 с (66.9 с на цель в 0.23 м). В другой пробе того же сеанса корпус
простоял так 42 с, оба срыва — штатной проверкой.

Признак: `SPIN_WINDOW_S` подряд контроллер не командовал ход, корпус в покое (вдвое строже порогов
«сдвинулся»), и рядом с корпусом — ближе стопа защиты — клетки препятствия. Команды он не требует: у
FollowPath нет режима стоянки, пять секунд без движения рядом с препятствием и есть отказ прогресса, а
наименьший образец DWB — не решение стоять, а всё, что ему осталось. Числа — у констант ниже.
"""

from __future__ import annotations

import math
from typing import Iterable, Optional, Sequence, Tuple

from rob_box_teleop.proximity import Body, Thresholds

Pose = Tuple[float, float, float]

# Те же байты, что nav2_costmap_2d::LETHAL_OBSTACLE / INSCRIBED_INFLATED_OBSTACLE.
# Свой порог не вводим: это шкала costmap, а не дистанция.
LETHAL_COST = 254
INSCRIBED_COST = 253

# Окно короче movement_time_allowance (30 с): за 30 с DWB у стены набирает
# радиус 0.08 м вдоль стены, и признак никогда не сошёлся бы. 2 с — 40 тиков
# контроллера (20 Гц), меньше failure_tolerance (0.3 с) не берём: одиночный
# тик «нет траектории» — не упор.
STUCK_WINDOW_S = 2.0
# Команда должна держаться дольше trans_stopped_velocity-окна DWB, иначе
# нулевой twist между траекториями выглядит как «команды не было».
CMD_HOLD_S = 0.3
# |twist| ниже этого — не команда. Тот же порог, что у защиты (moving_v):
# нового числа модуль не вводит.
CMD_EPS = Thresholds().moving_v
# Смещение центра меньше required_movement_radius (nav2_params.yaml) — не
# прогресс. Тот же радиус, не новый.
PROGRESS_RADIUS_M = 0.08
# Размах курса за окно больше этого — корпус поворачивается, а не упёрт (#5512). То же число,
# после которого DWB считает, что корпус сдвинулся, и снимает запрет Oscillation
# (oscillation_reset_angle, умолчание dwb_critics 0.2 рад; в nav2_params.yaml не переопределено).
# На развороте 0.6 рад/с это треть секунды; качание упёртого корпуса на ±0.1 рад порог не берёт.
PROGRESS_YAW_RAD = 0.2
# Клетка по курсу ближе этого — упор. Тот же stop_m защиты (коридор хода,
# proximity.py), не новый порог. side_stop_m (0.08) тут молчит: защита
# держит стоп, пока команда толкает в препятствие ближе 0.20 м, и полоса
# 0.08 м перед носом пуста — отказ не ставится, BackUp не тикается.
# Инфляция 0.55 м сама по себе не lethal/inscribed: порог смотрит только
# эти две стоимости, не серую инфляцию.
BLOCK_GAP_M = Thresholds().stop_m

# --- запертый разворот на месте (#5551) ---
# Сколько корпус должен простоять без команды хода. Дольше, чем финальному подъезду (`yaw_at_goal`, вход
# twist_mux выше Nav2) нужно на свой вердикт «упор»: 3 с (`STALL_AFTER_S`) плюс такты захвата пола. Подъезд
# толкает корпус под полом контроллера и сам запоминает, куда упёрся; сорви контроллер FollowPath раньше —
# подъезд после recovery начинал бы с того же хода в стену. При 5 с первый вердикт подъезд выносит в этом
# FollowPath, второй — в следующем, и до recovery оба записаны. Равенство держит тест
# (test_spin_window_outlasts_the_final_approach_verdict).
SPIN_WINDOW_S = 5.0
# Покой — половина порогов «сдвинулся». Записи стенда HIL 12.12.2026 (47 проб, из них пять маршрутов по
# 12 кабинетов), колёсная одометрия, окна 5 с без команды хода: упёртый корпус — смещение 0.000 м, размах
# курса до 0.02 рад (импульсы под порогом «в движении» защиты); в 33 пробах без упора такого окна нет даже
# на 2 с — медленный доворот подъезда и DWB даёт от 0.08 рад за 2 с. Шум /odom (icp_odom) стоящего робота,
# замер 12.12.2026 на Main Pi, 32 с: 0.007 м и 0.016 рад за 5 с — в 5.5 и 6 раз ниже порогов.
REST_RADIUS_M = PROGRESS_RADIUS_M / 2
REST_YAW_RAD = PROGRESS_YAW_RAD / 2
# Клеток препятствия у корпуса — не меньше стольких: одиночная клетка-призрак не упор. То же число, что
# min_points защиты.
SPIN_MIN_CELLS = Thresholds().min_points


class StuckAgainst:
    """Копит окно и говорит, засчитан ли отказ «упёрся»."""

    def __init__(
        self,
        window_s: float = STUCK_WINDOW_S,
        cmd_hold_s: float = CMD_HOLD_S,
        cmd_eps: float = CMD_EPS,
        progress_radius_m: float = PROGRESS_RADIUS_M,
        block_gap_m: float = BLOCK_GAP_M,
        progress_yaw_rad: float = PROGRESS_YAW_RAD,
        spin_window_s: float = SPIN_WINDOW_S,
        rest_radius_m: float = REST_RADIUS_M,
        rest_yaw_rad: float = REST_YAW_RAD,
    ) -> None:
        self.window_s = window_s
        self.cmd_hold_s = cmd_hold_s
        self.cmd_eps = cmd_eps
        self.progress_radius_m = progress_radius_m
        self.progress_yaw_rad = progress_yaw_rad
        self.block_gap_m = block_gap_m
        self.spin_window_s = spin_window_s
        self.rest_radius_m = rest_radius_m
        self.rest_yaw_rad = rest_yaw_rad
        self._samples: list[tuple[float, Pose, bool]] = []
        self._cmd_since: Optional[float] = None
        self._last_motion_course: float = 0.0
        self._last_course_time = -math.inf

    def reset(self) -> None:
        self._samples.clear()
        self._cmd_since = None
        self._last_motion_course = 0.0
        self._last_course_time = -math.inf

    def update(self, now_s: float, pose: Pose, commanded: bool, vx: float = 0.0) -> bool:
        """Один тик контроллера. ``True`` — отказ прогресса засчитан."""
        if self._samples:
            dt = now_s - self._samples[-1][0]
            if dt == 0:
                return False
            if dt < 0 or dt > self.cmd_hold_s:
                self.reset()
        if abs(vx) > self.cmd_eps:
            self._last_motion_course = vx
            self._last_course_time = now_s
        if commanded:
            if self._cmd_since is None:
                self._cmd_since = now_s
        else:
            self._cmd_since = None
        held = commanded and self._cmd_held(now_s)
        self._samples.append((now_s, pose, held))
        # Хранится длинное из двух окон: упор по курсу смотрит последние window_s, запертый разворот —
        # spin_window_s. Keep the last pose at or before the boundary, even between controller ticks.
        del self._samples[: self._anchor(max(self.window_s, self.spin_window_s))]
        return self.refused()

    def course(self, now_s: float) -> float:
        """Курс для карты: знак последней ненулевой ``vx`` в окне.

        Ноль на этом тике курс не стирает. DWB при лобовом упоре публикует
        не ноль, а исключение; ноль пишет controller_server в catch. Курс
        берётся из команды, которая была до этого нуля.
        """
        if self._last_course_time < now_s - self.window_s:
            return 0.0
        return self._last_motion_course

    def refused(self) -> bool:
        window = self._window(self.window_s)
        if window is None:
            return False
        cutoff = self._samples[-1][0] - self.window_s
        if not any(held and t >= cutoff for t, _, held in window):
            return False
        if self._moved_enough(window, self.progress_radius_m, self.progress_yaw_rad):
            return False
        return True

    def spin_refused(self) -> bool:
        """Разворот на месте заперт (#5551): всё длинное окно хода не командовали, и корпус в покое.

        Команды признак не требует (заголовок модуля). Препятствие у корпуса проверяет вызывающий
        (``spin_blocked``): без него это стоянка под чужим замком руля, её ловит штатная проверка.
        """
        window = self._window(self.spin_window_s)
        if window is None:
            return False
        if self._last_course_time >= self._samples[-1][0] - self.spin_window_s:
            return False
        return not self._moved_enough(window, self.rest_radius_m, self.rest_yaw_rad)

    def note_blocked(self, blocked: bool) -> bool:
        """Отказ только вместе с препятствием по курсу. Без него — нет."""
        return blocked and self.refused()

    def _cmd_held(self, now_s: float) -> bool:
        return self._cmd_since is not None and now_s - self._cmd_since >= self.cmd_hold_s

    def _anchor(self, window_s: float) -> int:
        """Индекс последнего замера не позже начала окна; 0, если такого нет."""
        cutoff = self._samples[-1][0] - window_s
        anchor = 0
        while anchor + 1 < len(self._samples) and self._samples[anchor + 1][0] <= cutoff:
            anchor += 1
        return anchor

    def _window(self, window_s: float) -> Optional[list[tuple[float, Pose, bool]]]:
        """Замеры окна, начиная с опорного. ``None`` — окно ещё не накоплено."""
        if len(self._samples) < 2:
            return None
        anchor = self._anchor(window_s)
        if self._samples[anchor][0] > self._samples[-1][0] - window_s:
            return None
        return self._samples[anchor:]

    def _moved_enough(self, window: Sequence[tuple[float, Pose, bool]], radius_m: float, yaw_rad: float) -> bool:
        """Смещение центра больше радиуса или размах курса в окне больше порога — прогресс.

        Курс меряется размахом, а не отклонением от начала окна: корпус, который повернул в одну сторону и
        вернулся, двигался, хотя курс у него прежний. Стенд HIL 12.12.2026, случай 1: контроллер 0.6 с вёл нос
        в одну сторону, подъезд развернул его в другую — к срыву корпус шёл на 0.6 рад/с, курс отличался от
        начала окна на 0.23 рад, размах был 0.46.
        """
        sx, sy, syaw = window[0][1]
        low = high = 0.0
        for _, (x, y, yaw), _ in window:
            if math.hypot(x - sx, y - sy) > radius_m:
                return True
            turn = math.remainder(yaw - syaw, 2.0 * math.pi)
            low, high = min(low, turn), max(high, turn)
            if high - low > yaw_rad:
                return True
        return False


def controller_stuck(
    now_s: float,
    x: float,
    y: float,
    vx: float,
    wz: float,
    origin_x: float,
    origin_y: float,
    resolution: float,
    size_x: int,
    size_y: int,
    costs: Sequence[int],
    body: Body = Body(-0.3036, 0.3064, -0.3025, 0.3025),
    state: Optional[StuckAgainst] = None,
    yaw: float = 0.0,
) -> bool:
    """Один тик из controller_server (#5003). ``True`` — отказ прогресса.

    ``body`` — footprint local_costmap (nav2_params.yaml, замер 04.11).
    ``(x, y, yaw)`` — поза ``base_footprint`` в кадре карты (у контроллера
    это ``odom``). Полоса курса ищется от этой позы, не от начала карты.
    Контроллер зовёт раз за тик и держит ``state`` между тиками; без него
    окно копится в модуле, потому что C++ своего состояния не хранит.
    """
    held = command_is_motion(vx, wz)
    checker = _CONTROLLER_STATE if state is None else state
    # Курс — последняя ненулевая vx в окне, не vx этого тика: после
    # NoLegalTrajectoriesException controller_server пишет ноль.
    if checker.update(now_s, (x, y, yaw), held, vx) and course_blocked(
        body,
        origin_x,
        origin_y,
        resolution,
        size_x,
        size_y,
        costs,
        checker.course(now_s),
        robot_x=x,
        robot_y=y,
        robot_yaw=yaw,
    ):
        return True
    # Запертый разворот (#5551): хода не командовали всё длинное окно, корпус в покое, у корпуса препятствие.
    return checker.spin_refused() and spin_blocked(
        body, origin_x, origin_y, resolution, size_x, size_y, costs, robot_x=x, robot_y=y, robot_yaw=yaw
    )


_CONTROLLER_STATE = StuckAgainst()


def reset_controller_state() -> None:
    """Новая цель FollowPath: окно упора начинается заново."""
    _CONTROLLER_STATE.reset()


def command_is_motion(vx: float, wz: float, cmd_eps: float = CMD_EPS) -> bool:
    """Ненулевая команда: |v| или |w| выше порога «стоим»."""
    return abs(vx) > cmd_eps or abs(wz) > cmd_eps


def course_blocked(
    body: Body,
    origin_x: float,
    origin_y: float,
    resolution: float,
    size_x: int,
    size_y: int,
    costs: Sequence[int],
    vx: float,
    gap_m: float = BLOCK_GAP_M,
    lethal: int = INSCRIBED_COST,
    robot_x: float = 0.0,
    robot_y: float = 0.0,
    robot_yaw: float = 0.0,
) -> bool:
    """По курсу команды в costmap есть препятствие ближе ``gap_m`` от корпуса.

    ``costs`` — строка за строкой, как ``Costmap2D::getCharMap`` (index =
    my * size_x + mx). Курс — знак ``vx`` (вперёд/назад в ``base_footprint``);
    нулевой ``vx`` курса не имеет, отказ по карте не ставится.

    Полоса ищется в кадре корпуса, затем переводится в кадр карты. Локальная
    карта контроллера живёт в ``odom`` (nav2_params.yaml ``global_frame``), а
    ``(robot_x, robot_y, robot_yaw)`` — поза ``base_footprint`` в этом кадре.
    Ноль по умолчанию оставляет старый вызов: карта, чьё начало совпало с
    корпусом. Мировые координаты корпуса как координаты клетки — не то: у
    стены Depot корпус стоит на метрах, а полоса 0.08 м от края ищется у
    начала карты и стену не видит (#5003).
    """
    if resolution <= 0.0 or abs(vx) <= CMD_EPS:
        return False
    if len(costs) < size_x * size_y:
        return False
    for mx, my in cells_ahead_in_map(
        body,
        origin_x,
        origin_y,
        resolution,
        size_x,
        size_y,
        vx,
        gap_m,
        robot_x,
        robot_y,
        robot_yaw,
    ):
        if costs[my * size_x + mx] >= lethal:
            return True
    return False


def spin_blocked(
    body: Body,
    origin_x: float,
    origin_y: float,
    resolution: float,
    size_x: int,
    size_y: int,
    costs: Sequence[int],
    gap_m: float = BLOCK_GAP_M,
    min_cells: int = SPIN_MIN_CELLS,
    robot_x: float = 0.0,
    robot_y: float = 0.0,
    robot_yaw: float = 0.0,
) -> bool:
    """У корпуса, с любой стороны, не меньше ``min_cells`` клеток препятствия ближе ``gap_m`` (#5551).

    Разворот на месте курса не имеет: углы корпуса заметают круг, и мешает препятствие с любого борта.
    ``gap_m`` — тот же стоп защиты в коридоре хода (0.20 м). В него входят её порог разворота на месте
    (``spin_stop(w)``, до 0.10 м на 0.6 рад/с) с запасом отпускания 0.05 м и полклетки карты, и расстояние,
    с которого разворот отвергает DWB: описанный радиус габарита с запасом карты 0.459 м против вписанного 0.3025 —
    стена ближе 0.157 м от борта.

    Считается только ``LETHAL_COST`` — клетка, куда попал луч лидара. Вписанная инфляция (253) окружает
    препятствие на 0.32 м и у стены коридора есть всегда: по ней любая стоянка у стены была бы упором.
    Клетки внутри корпуса не в счёт, как точки скана у защиты.
    """
    if resolution <= 0.0 or len(costs) < size_x * size_y:
        return False
    cos_yaw = math.cos(robot_yaw)
    sin_yaw = math.sin(robot_yaw)
    reach = math.hypot(max(-body.x_min, body.x_max), max(-body.y_min, body.y_max)) + gap_m
    mx_low = max(0, math.floor((robot_x - reach - origin_x) / resolution))
    mx_high = min(size_x - 1, math.floor((robot_x + reach - origin_x) / resolution))
    my_low = max(0, math.floor((robot_y - reach - origin_y) / resolution))
    my_high = min(size_y - 1, math.floor((robot_y + reach - origin_y) / resolution))
    cells = 0
    for my in range(my_low, my_high + 1):
        for mx in range(mx_low, mx_high + 1):
            if costs[my * size_x + mx] != LETHAL_COST:
                continue
            dx = origin_x + (mx + 0.5) * resolution - robot_x
            dy = origin_y + (my + 0.5) * resolution - robot_y
            if not near_body(body, dx * cos_yaw + dy * sin_yaw, -dx * sin_yaw + dy * cos_yaw, gap_m):
                continue
            cells += 1
            if cells >= min_cells:
                return True
    return False


def near_body(body: Body, local_x: float, local_y: float, gap_m: float = BLOCK_GAP_M) -> bool:
    """Точка в кадре корпуса — снаружи него и не дальше ``gap_m`` от контура."""
    return 0.0 < body.gap(local_x, local_y) <= gap_m


def cells_ahead_in_map(
    body: Body,
    origin_x: float,
    origin_y: float,
    resolution: float,
    size_x: int,
    size_y: int,
    vx: float,
    gap_m: float = BLOCK_GAP_M,
    robot_x: float = 0.0,
    robot_y: float = 0.0,
    robot_yaw: float = 0.0,
) -> Iterable[Tuple[int, int]]:
    """Клетки полосы по курсу в индексах карты.

    Полоса задана в ``base_footprint`` (от края корпуса до ``gap_m``, без
    самого корпуса). Клетка попадает, если её центр, переведённый в корпус,
    лежит в этой полосе. Так стена впереди корпуса находится и когда начало
    карты — в ``odom``, а не в корпусе.
    """
    cos_yaw = math.cos(robot_yaw)
    sin_yaw = math.sin(robot_yaw)
    forward = vx > 0.0
    seen: set[Tuple[int, int]] = set()
    for bx, by in _body_strip(body, vx, gap_m, resolution):
        wx = robot_x + bx * cos_yaw - by * sin_yaw
        wy = robot_y + bx * sin_yaw + by * cos_yaw
        mx = math.floor((wx - origin_x) / resolution)
        my = math.floor((wy - origin_y) / resolution)
        if mx < 0 or my < 0 or mx >= size_x or my >= size_y:
            continue
        cx = origin_x + (mx + 0.5) * resolution
        cy = origin_y + (my + 0.5) * resolution
        # Центр клетки обратно в корпус: полоса режется по нему, не по углу.
        dx, dy = cx - robot_x, cy - robot_y
        local_x = dx * cos_yaw + dy * sin_yaw
        local_y = -dx * sin_yaw + dy * cos_yaw
        if not _in_body_strip(body, local_x, local_y, forward, gap_m):
            continue
        cell = (mx, my)
        if cell not in seen:
            seen.add(cell)
            yield cell


def _body_strip(body: Body, vx: float, gap_m: float, resolution: float) -> Iterable[Tuple[float, float]]:
    """Точки полосы в кадре корпуса, шаг мельче клетки: центр клетки не пропустим."""
    forward = vx > 0.0
    edge = body.x_max if forward else body.x_min
    reach = edge + gap_m if forward else edge - gap_m
    x0, x1 = (edge, reach) if forward else (reach, edge)
    step = resolution / 2.0 if resolution > 0.0 else gap_m
    x = x0
    while x <= x1 + 1e-9:
        y = body.y_min
        while y <= body.y_max + 1e-9:
            yield x, y
            y += step
        x += step


def _in_body_strip(body: Body, local_x: float, local_y: float, forward: bool, gap_m: float) -> bool:
    """Центр клетки в полосе курса: за краем корпуса, не дальше ``gap_m``, в ширине корпуса."""
    edge = body.x_max if forward else body.x_min
    if forward and local_x <= edge:
        return False
    if not forward and local_x >= edge:
        return False
    if abs(local_x - edge) > gap_m:
        return False
    return body.y_min <= local_y <= body.y_max
