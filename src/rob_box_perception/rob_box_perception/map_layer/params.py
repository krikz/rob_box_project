"""Пороги семантического слоя карты (ADR-0169 §2.3–2.4) — все в одном месте.

Пометка «замер» — запись мастерской 21.12.2026 (камера 5 кадров/с, стул в 0,7–1,5 м, оборот робота на месте), она
же в тесте ``test/unit/map_layer/test_workshop_4369.py``. Остальное — начальная оценка ADR.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from rob_box_perception.map_layer.model import Pose


def _require(condition: bool, rule: str) -> None:
    if not condition:
        raise ValueError(f"пороги слоя карты: нужно {rule}")


@dataclass(frozen=True)
class MapLayerParams:
    """Рождение, место и подтверждение Предмета; неверная комбинация — ``ValueError`` сразу."""

    #: Подтверждений и разных ракурсов до confirmed и окно, за которое кандидат должен их набрать, с.
    confirm_hits: int = 5
    confirm_views: int = 2
    confirm_window_sec: float = 600.0
    #: Ворота сопоставления: не меньше первого, иначе половина ширины плюс второе, м.
    match_min_m: float = 0.6
    match_extent_extra_m: float = 0.3
    #: Ближе этого (или внутри ширины предмета) второй того же класса — он же, м. Замер: две рамки на одном стуле в
    #: одном кадре — точки в 0,11–0,12 м друг от друга, без этого правила второй стул подтверждался.
    same_item_m: float = 0.5
    #: Дальность вклада, м: там мерена глубина.
    min_distance_m: float = 0.6
    max_distance_m: float = 4.0
    #: Сдвиг или поворот камеры, с которого ракурс новый.
    view_min_move_m: float = 0.5
    view_min_yaw_rad: float = math.radians(20.0)
    max_seen_from: int = 8
    #: Сколько последних попаданий держат место и ширину: сдвинутый в пределах ворот предмет догоняется.
    place_memory_hits: int = 30

    def __post_init__(self) -> None:
        _require(self.confirm_hits >= 1, "confirm_hits >= 1")
        _require(self.confirm_views >= 1, "confirm_views >= 1")
        _require(self.max_seen_from >= self.confirm_views, "max_seen_from >= confirm_views")
        _require(self.confirm_window_sec > 0, "confirm_window_sec > 0")
        _require(self.match_min_m > 0, "match_min_m > 0")
        _require(0 < self.same_item_m <= self.match_min_m, "0 < same_item_m <= match_min_m")
        _require(0 < self.min_distance_m < self.max_distance_m, "0 < min_distance_m < max_distance_m")
        _require(self.place_memory_hits >= 1, "place_memory_hits >= 1")

    def gate(self, extent_m: float) -> float:
        """Дальше этого от Предмета такой ширины увиденное — уже не он, м."""
        return max(self.match_min_m, extent_m / 2.0 + self.match_extent_extra_m)

    def is_new_view(self, before: Pose, now: Pose) -> bool:
        """Камера смотрит с другого места или под другим углом: ошибка прошлого ракурса не повторится."""
        return before.distance_to(now.x, now.y) >= self.view_min_move_m or before.turn_to(now) >= self.view_min_yaw_rad


@dataclass(frozen=True)
class ViewParams:
    """Камера и Ожидаемая видимость: где предмет обязан найтись, если он на месте."""

    #: Горизонтальное поле зрения: fx 919,1 при ширине кадра 1280 (OAK-D робота, ``rob_box.xacro`` — 1,2165 рад).
    camera_hfov_rad: float = math.radians(69.7)
    #: Рамка обрезана: упёрлась в край кадра (доля ширины) или шире этой доли кадра. Замер: открытый стеллаж во весь
    #: кадр детектор зовёт холодильником (0,57–0,78), и без этого правила холодильник подтверждался.
    cut_edge_share: float = 0.0125
    cut_width_share: float = 0.8
    #: Запас до края поля зрения. Замер: у края стул виден частично, и детектор молчит 14 кадров подряд.
    edge_margin_rad: float = math.radians(3.0)
    #: Дальность, на которой промах считается, м. Ближе метра предмет по высоте в кадр не помещается.
    min_distance_m: float = 1.0
    max_distance_m: float = 4.0
    #: Быстрее — кадр смазан, рад/с.
    max_turn_rate: float = 0.5
    #: Человек дальше предмета больше чем на столько его не заслоняет, м.
    blocker_slack_m: float = 0.5
    #: С этого значения клетка карты занята (``nav_msgs/OccupancyGrid``: 0–100, −1 — неизвестно).
    occupied_from: int = 50

    def __post_init__(self) -> None:
        _require(0 < self.camera_hfov_rad < math.pi, "0 < camera_hfov_rad < π")
        _require(0 <= self.cut_edge_share < 0.5, "0 <= cut_edge_share < 0.5")
        _require(0 < self.cut_width_share <= 1, "0 < cut_width_share <= 1")
        _require(0 <= self.edge_margin_rad < self.camera_hfov_rad / 2, "0 <= edge_margin_rad < camera_hfov_rad / 2")
        _require(0 < self.min_distance_m < self.max_distance_m, "0 < min_distance_m < max_distance_m")
        _require(self.max_turn_rate > 0, "max_turn_rate > 0")


@dataclass(frozen=True)
class AgingParams:
    """Старение промахами и подозрение на локализацию."""

    #: Столько кадров подряд и не меньше стольких секунд предмет обязан быть виден и не найден, чтобы это был промах.
    #: Одних кадров мало: запись мастерской — 5 кадров/с, а детектор на роботе отдаёт 2. Замер: стул на месте и целиком
    #: в кадре детектор находит в 85 % кадров, самая длинная серия пропусков — 6, это 1,2 с.
    miss_frames: int = 5
    miss_sec: float = 2.4
    #: Следующий промах — не раньше этого, с: стоянка перед пустым местом — один промах.
    miss_gap_sec: float = 30.0
    #: И с нового ракурса, если робот не отъезжал от места промаха хотя бы на столько, м.
    left_m: float = 1.5
    #: Два разных предмета (не стулья) не найдены за это время, и ни один известный не увиден, — подозрение, с.
    suspicion_window_sec: float = 120.0
    #: Столько ждём подтверждения локализации; дальше верим глазам: мебель переставили, с.
    suspicion_timeout_sec: float = 600.0

    def __post_init__(self) -> None:
        _require(self.miss_frames >= 1, "miss_frames >= 1")
        _require(self.miss_sec >= 0, "miss_sec >= 0")
        _require(self.miss_gap_sec >= 0, "miss_gap_sec >= 0")
        _require(self.left_m > 0, "left_m > 0")
        _require(self.suspicion_window_sec > 0, "suspicion_window_sec > 0")
        _require(self.suspicion_timeout_sec > 0, "suspicion_timeout_sec > 0")


@dataclass(frozen=True)
class PortraitParams:
    """Описание и кличка Предмета (ADR-0169 §3): какой кадр показать облачной модели и сколько раз спросить."""

    #: Рамка предмета меньше — примет не разглядеть, пикселей по каждой стороне.
    min_side_px: float = 64.0
    #: Дальность, м: ближе предмет не помещается в кадр, дальше он мелок.
    min_distance_m: float = 0.8
    max_distance_m: float = 4.0
    #: Лицо, замеченное не дальше этого по времени от кадра, могло попасть в вырезку, с.
    face_slack_sec: float = 1.0
    #: Столько ответов на один Предмет и не чаще раза в столько, с.
    max_tries: int = 3
    pause_sec: float = 3600.0
    #: Столько ответов «это другая вещь» подряд — и Предмета нет: ошибся детектор.
    rejections_to_drop: int = 2

    def __post_init__(self) -> None:
        _require(self.min_side_px > 0, "min_side_px > 0")
        _require(0 < self.min_distance_m < self.max_distance_m, "0 < min_distance_m < max_distance_m")
        _require(self.face_slack_sec >= 0, "face_slack_sec >= 0")
        _require(self.pause_sec > 0, "pause_sec > 0")
        _require(1 <= self.rejections_to_drop <= self.max_tries, "1 <= rejections_to_drop <= max_tries")


@dataclass(frozen=True)
class GateParams:
    """Ворота локализации: когда позе кадра можно верить (ADR-0169 §2.4)."""

    #: Путь без единой привязки к карте, дальше которого позе не верим, м. Стенд HIL 10.12.2026 (#5379): на исправном
    #: маршруте между привязками самое большее 0,45 м, с неверной позой привязок нет вовсе.
    max_unlinked_m: float = 1.5
    #: Шаг, которым считается путь: выше дрожания позы стоящего робота (0,035 м), м.
    path_step_m: float = 0.10
    #: Скачок поправки ``map → odom`` — как у сторожа позы (``pose_keeper.py``, #5339).
    max_jump_m: float = 0.25
    max_jump_deg: float = 5.0
    #: Столько покоя после потери или скачка, с.
    settle_sec: float = 10.0
    #: Столько кадр ждёт привязки. Не дождался — пропадает: верна ли его поза, не узнать, с.
    hold_sec: float = 30.0

    def __post_init__(self) -> None:
        _require(0 < self.path_step_m < self.max_unlinked_m, "0 < path_step_m < max_unlinked_m")
        _require(self.max_jump_m > 0 and self.max_jump_deg > 0, "пороги скачка > 0")
        _require(self.settle_sec >= 0, "settle_sec >= 0")
        _require(self.hold_sec > 0, "hold_sec > 0")


@dataclass(frozen=True)
class SignParams:
    """Надписи карты (#7302): какую считать прежней и когда месту верить. Пока без замера на роботе."""

    #: Кадр детектора к кадру чтения — не дальше, с: на роботе детектор отдаёт два кадра в секунду.
    near_sec: float = 0.6
    #: Между соседними кадрами камера не повернулась больше, рад: в развороте место надписи уезжает. Кадр только с одной
    #: стороны — место камеры то же, если робот стоит: за ``near_sec`` сдвинулся не больше, м.
    turn_rad: float = math.radians(15.0)
    still_m: float = 0.15
    #: Дальше глубине камеры не верим, м.
    max_distance_m: float = 5.0
    #: Тот же текст не дальше этого — та же надпись, м; похожи буквы не меньше чем на столько.
    same_sign_m: float = 0.8
    same_text_share: float = 0.85
    #: Другой текст ближе этого, на той же высоте и с той же стороны — листок сменили, м и рад.
    same_spot_m: float = 0.3
    same_height_m: float = 0.15
    same_side_rad: float = math.radians(60.0)
    #: Сколько последних чтений держат место.
    place_memory_reads: int = 5
    #: Надписей на карте не больше: сверх — забываем давно прочитанную.
    max_signs: int = 100

    def __post_init__(self) -> None:
        _require(self.near_sec > 0 and self.still_m > 0 and self.turn_rad > 0, "near_sec, still_m, turn_rad > 0")
        _require(0 < self.same_spot_m <= self.same_sign_m < self.max_distance_m, "same_spot_m <= same_sign_m")
        _require(0 < self.same_text_share <= 1, "0 < same_text_share <= 1")
        _require(self.place_memory_reads >= 1 and self.max_signs >= 1, "place_memory_reads, max_signs >= 1")


@dataclass(frozen=True)
class WallParams:
    """Стены карты (ADR-0169 §2.6): какой ряд занятых клеток считать стеной."""

    #: Стены видно хотя бы на столько, м. Начальное значение ADR.
    min_length_m: float = 1.0
    #: Клетка дальше этого от прямой — уже не эта стена, м: толщина стены в две клетки и дрожание лидара.
    on_line_m: float = 0.10
    #: Второй стены ближе этого нет, м: у толстой стены на карте два края.
    same_wall_m: float = 0.20
    #: Просвет на прямой шире этого — дверь: по ту сторону стена другая, м. Уже 0,6 м дверей не бывает.
    door_m: float = 0.5
    #: Столько стены может прятаться за мебелью, если по обе стороны её видно не меньше второго, м.
    hidden_m: float = 3.0
    anchor_m: float = 0.4
    #: Доля занятых среди виденных клеток. Ниже — ряд ножек или край кустов, а не стена.
    min_density: float = 0.6
    #: Мебель посреди комнаты: островок толще первого и мельче второго, м. Перегородка в доме — 0,1 м.
    thick_m: float = 0.25
    room_m: float = 2.0
    #: Лицо вещи, которую лидар видел только спереди: не длиннее первого, м, а сбоку и за ней смотрим на столько, м.
    front_m: float = 2.5
    around_m: float = 0.3
    #: Шаг угла, градусы: дальше прямую уточняют сами клетки. Замер: шаг 1° даёт те же стены вдвое дольше.
    angle_step_deg: float = 2.0
    #: С этого значения клетка карты занята.
    occupied_from: int = ViewParams.occupied_from

    def __post_init__(self) -> None:
        _require(0 < self.on_line_m <= self.same_wall_m, "0 < on_line_m <= same_wall_m")
        _require(0 < self.door_m < self.min_length_m, "0 < door_m < min_length_m")
        _require(self.hidden_m >= 0 and self.anchor_m >= 0, "hidden_m >= 0, anchor_m >= 0")
        _require(0 < self.min_density <= 1, "0 < min_density <= 1")
        _require(0 < self.thick_m < self.room_m, "0 < thick_m < room_m")
        _require(self.min_length_m <= self.front_m and 0 < self.around_m, "min_length_m <= front_m, around_m > 0")
        _require(0 < self.angle_step_deg <= 10, "0 < angle_step_deg <= 10")
