"""Честный разбор исхода Nav2-цели и вызова сервиса (карточка #3789, ADR-0148).

Раньше ``_send_nav_goal`` считал успехом любой ответ Nav2, в том числе
``ABORTED`` и ``CANCELED``, а ``finish_mapping`` / ``load_map`` отвечали
«готово», не дождавшись ответа сервиса. Робот говорил «Приехал», не доехав.

Здесь решение «успех или нет» и фраза о нём строятся кодом из результата
исполнения — LLM только озвучивает готовое. Модуль ROS-free: статусы
``action_msgs/msg/GoalStatus`` продублированы числами (они часть опубликованного
интерфейса ROS 2 и не меняются), чтобы тесты шли без ``rclpy``.
"""

import math
import os
from dataclasses import dataclass
from typing import Any, Dict, Iterable, Mapping, Optional

from rob_box_dialog import knowledge as kn

# action_msgs/msg/GoalStatus
GOAL_STATUS_UNKNOWN = 0
GOAL_STATUS_ACCEPTED = 1
GOAL_STATUS_EXECUTING = 2
GOAL_STATUS_CANCELING = 3
GOAL_STATUS_SUCCEEDED = 4
GOAL_STATUS_CANCELED = 5
GOAL_STATUS_ABORTED = 6

# Виды исхода навигации.
NAV_SUCCEEDED = "succeeded"
NAV_ABORTED = "aborted"
NAV_CANCELED = "canceled"
NAV_TIMEOUT = "timeout"
#: Nav2 отклонил цель при приёме. Причина одна: сервер действия ещё или уже не активен (``nav2_ros_common``,
#: ``SimpleActionServer::handle_goal``). О самой точке это не говорит ничего: до недостижимой точки Nav2 цель принимает
#: и потом прерывает - это :data:`NAV_ABORTED`.
NAV_REJECTED = "rejected"
NAV_NO_RESPONSE = "no_response"
NAV_SERVER_UNAVAILABLE = "server_unavailable"
NAV_UNKNOWN_STATUS = "unknown_status"
#: Nav2 ответил успехом, но поза на карте за поездку потеряла опору (#4495, ``core.localization_check``).
NAV_LOCALIZATION_LOST = "localization_lost"
#: Поездку снял сторож локализации (#5379): ``/odom`` или поза узла карты молчали дольше порога, цель отменена
#: (``rob_box_nav_common.localization_guard_status``). Вид исхода — контракт с ядром диалога (``kn.NAV_FAILURE_OUTCOMES``,
#: ядро 0.7.85): пока пин ядра его не знает, тул отдаёт прежнее ``canceled`` (:func:`guard_outcome_supported`).
NAV_LOCALIZATION_GUARD = "localization_guard"
#: Цель снял сторож продвижения к цели (#6753): путь до неё не сокращался — цель за стеной, к ней не пробраться
#: (``rob_box_nav_common.goal_progress_status``). Вид исхода — контракт с ядром диалога (``kn.NAV_FAILURE_OUTCOMES``,
#: ``kn.NAV_GOAL_STALLED``): пока пин ядра его не знает, тул отдаёт прежнее ``canceled`` (:func:`stall_outcome_supported`).
NAV_GOAL_STALLED = "goal_stalled"
#: twist_mux глушит cmd_vel (priority 10): /joystick_lock или /teleop_lock = True (залипший замок, timeout 0.0).
NAV_LOCK_HELD = "lock_held"
#: Замка ещё не видели: «свободно» и «занято» одинаково не доказаны (#4694, #3789).
NAV_LOCK_UNKNOWN = "lock_unknown"
#: Цель сняла следующая цель Nav2 (#5632): вторая команда поверх поездки или цель с карты мостика. Nav2 (Humble и
#: 1.5.4: ``SimpleActionServer::accept_pending_goal``) завершает прежнюю цель статусом ABORTED, но это не отказ: робот
#: едет, только в другое место. Значение - контракт с
#: ядром диалога (``kn.NAV_PREEMPTED``, ядро о таком исходе молчит).
NAV_PREEMPTED = kn.NAV_PREEMPTED

# Виды исхода вызова сервиса.
SVC_OK = "ok"
SVC_ERROR = "service_error"
SVC_UNAVAILABLE = "unavailable"
SVC_TIMEOUT = "timeout"
SVC_NO_RESPONSE = "no_response"

# action_msgs/srv/CancelGoal: коды ответа (часть опубликованного интерфейса ROS 2).
CANCEL_ERROR_NONE = 0
CANCEL_ERROR_REJECTED = 1
CANCEL_ERROR_UNKNOWN_GOAL_ID = 2
CANCEL_ERROR_GOAL_TERMINATING = 3

# Виды исхода отмены цели (дополняют SVC_* — те же значения для сбоя вызова). Успехи — контракт с фразой кода диалога
# (``kn.STOP_TOOL_PHRASES``, #3789): значения оттуда.
CANCEL_CONFIRMED = kn.STOP_CONFIRMED
CANCEL_NO_ACTIVE_GOAL = kn.STOP_IDLE
CANCEL_REFUSED = "cancel_refused"


@dataclass(frozen=True)
class Outcome:
    """Исход операции: ``kind`` — машинный признак, ``error``/``message`` — текст."""

    kind: str
    success: bool
    error: Optional[str] = None
    message: Optional[str] = None


_NAV_FAILURES = {
    NAV_ABORTED: ("Nav2 прервал навигацию (ABORTED)", "Не доехал: навигация прервана"),
    NAV_CANCELED: ("Навигация отменена (CANCELED)", "Движение отменено, до точки не доехал"),
    NAV_TIMEOUT: ("Навигация превысила таймаут", "Не доехал до точки за отведённое время"),
    NAV_REJECTED: ("Nav2 не принял цель: сервер действия не активен", "Не поехал: навигация не приняла цель"),
    NAV_NO_RESPONSE: ("Nav2 не ответил на цель", "Навигация недоступна"),
    NAV_SERVER_UNAVAILABLE: ("Nav2 action server недоступен", "Навигация недоступна"),
    NAV_LOCALIZATION_LOST: (
        "Nav2 ответил SUCCEEDED, но локализация за поездку потеряна (#4495)",
        "Не уверен, что доехал: потерял, где нахожусь на карте",
    ),
    NAV_LOCK_HELD: (
        "Руль занят: twist_mux глушит cmd_vel (/joystick_lock или /teleop_lock)",
        "Руль занят, не поеду",
    ),
    NAV_LOCK_UNKNOWN: (
        "Не вижу замок twist_mux: нет сообщения /joystick_lock или /teleop_lock",
        "Не вижу замок, не поеду",
    ),
    NAV_PREEMPTED: (
        "Цель снята следующей целью навигации (preempted)",
        "Прежняя цель снята: еду по новой команде",
    ),
}


def guard_outcome_supported() -> bool:
    """Знает ли пин ядра вид исхода :data:`NAV_LOCALIZATION_GUARD` (фраза «Не доехал до точки …: потерял, где нахожусь
    на карте, — стою.»). Не знает — тул говорит ``canceled``, как до #5379: вид без фразы ядро не скажет, а таблица
    тула и список ядра обязаны совпадать (``test_issue_4344_nav_result_phrase``). Порядок выпусков ядра и монорепо
    поэтому не важен."""
    return NAV_LOCALIZATION_GUARD in kn.NAV_FAILURE_OUTCOMES


if guard_outcome_supported():
    _NAV_FAILURES[NAV_LOCALIZATION_GUARD] = (
        "Цель снял сторож локализации: /odom или поза узла карты молчат (#5379)",
        "Не доехал: потерял, где нахожусь на карте, — стою",
    )


def stall_outcome_supported() -> bool:
    """Знает ли пин ядра вид исхода :data:`NAV_GOAL_STALLED` (фраза «Не доехал до точки …: к ней не пробраться —
    остановился.»). Не знает — тул говорит ``canceled``, как до #6753; правило то же, что у
    :func:`guard_outcome_supported`."""
    return NAV_GOAL_STALLED in kn.NAV_FAILURE_OUTCOMES


if stall_outcome_supported():
    _NAV_FAILURES[NAV_GOAL_STALLED] = (
        "Цель снял сторож продвижения: путь до неё не сокращался (#6753)",
        "Не доехал: к точке не пробраться — остановился",
    )


def nav_outcome(kind: str, status: Optional[int] = None) -> Outcome:
    """Исход навигации по виду; успех — только ``NAV_SUCCEEDED``."""
    if kind == NAV_SUCCEEDED:
        return Outcome(NAV_SUCCEEDED, True)
    if kind in _NAV_FAILURES:
        error, message = _NAV_FAILURES[kind]
        return Outcome(kind, False, error, message)
    return Outcome(
        NAV_UNKNOWN_STATUS,
        False,
        f"Nav2 вернул неожиданный статус цели: {status!r}",
        "Не уверен, что доехал: навигация не подтвердила прибытие",
    )


#: Допуск цели по положению: ``xy_goal_tolerance`` goal checker'а Nav2 (``docker/main/config/nav2/nav2_params.yaml``).
NAV_XY_TOLERANCE_M = 0.25
#: Цель достигнута быстрее - робот уже стоял на ней: Nav2 не успел бы проехать (живой 04.11: Goal succeeded за 60 мс,
#: #4344).
NAV_INSTANT_S = 1.0


def arrival_kind(elapsed_s: float, start_distance_m: Optional[float] = None) -> str:
    """Как достигнута цель (#4344): робот уже стоял на ней (``kn.NAV_ALREADY_THERE``) или доехал (``kn.NAV_ARRIVED``).

    Уже стоял - Nav2 ответил успехом быстрее :data:`NAV_INSTANT_S` или путь до цели по обратной связи Nav2
    (наибольший ``distance_remaining``; ``None`` - обратной связи не было) не длиннее допуска цели.
    """
    if elapsed_s < NAV_INSTANT_S:
        return kn.NAV_ALREADY_THERE
    if start_distance_m is not None and start_distance_m <= NAV_XY_TOLERANCE_M:
        return kn.NAV_ALREADY_THERE
    return kn.NAV_ARRIVED


#: #5741: успех Nav2 опровергает его же обратная связь - свежая и с остатком пути больше допуска цели с запасом.
#: Свежая - пришла не раньше чем за ``NAV_FEEDBACK_FRESH_S`` до результата (Nav2 шлёт её с частотой дерева навигации,
#: ``bt_loop_duration`` 10 мс); старше - не свидетель, успеху верим, как раньше. Запас ``NAV_ARRIVAL_SLACK_M``: за время
#: свежести робот под Nav2 проезжает не больше 0.4 м (``velocity_smoother.max_velocity`` 0.2 м/с).
NAV_FEEDBACK_FRESH_S = 2.0
NAV_ARRIVAL_SLACK_M = 1.0


def arrival_refuted(remaining_m: Optional[float], feedback_age_s: Optional[float]) -> bool:
    """Опровергает ли обратная связь Nav2 его же успех (#5741).

    Nav2 (Humble и 1.5.4) закрывает цель как SUCCEEDED, когда её ``follow_path`` отменили извне: узел дерева поведения
    на «отменено» отвечает успехом (``BtActionNode::on_cancelled``, ``FollowPathAction::on_cancelled``). Стенд 14.12.2026: ответ «Уже стою на точке вахта»
    через 0.055 с, робот в 12 м от точки; обратная связь за эту цель - 41.4 м пути (наибольший остаток, последний
    тогда не записывался).

    ``remaining_m`` - остаток пути из последней обратной связи (``distance_remaining``), ``feedback_age_s`` - сколько
    секунд прошло от неё до результата. Обратной связи не было (``None``) - верим Nav2: так отвечает робот, который
    уже стоит на точке (#4344). Мерило - остаток пути, а не время в дороге: отмена посреди поездки приходит через
    минуты после старта, а объезд, который Nav2 строил и бросил, делает «путь в начале» длиннее пройденного.
    """
    if remaining_m is None or feedback_age_s is None:
        return False
    if feedback_age_s > NAV_FEEDBACK_FRESH_S:
        return False
    return remaining_m > NAV_XY_TOLERANCE_M + NAV_ARRIVAL_SLACK_M


#: Срок поездки к точке (#5632): не константа, а от длины пути. До #5632 тул ждал 120 с и отменял цель - на этаже
#: 58 м робот вставал посреди коридора в 35 м от точки. Темп с запасом: по этажу с разворотами и дверями выходило
#: 0.12-0.16 м/с (49 м за 366 с), то же правило у стенда этажа (``rob_box_sim.building_run.goal_timeout_s``).
TRIP_BASE_DEADLINE_S = 120.0
TRIP_PACE_MPS = 0.10
TRIP_PACE_MARGIN_S = 15.0
#: Потолок срока задаёт ядро диалога (``kn.TRIP_TOOL_CEILING_S``): его транспорт ждёт тул потолок + запас. Эта
#: переменная окружения важнее константы ядра - для стенда и проб; в штатном compose её нет.
TRIP_CEILING_ENV = "TRIP_TOOL_CEILING_S"


def _positive(value: Any) -> Optional[float]:
    """Положительное конечное число из числа или строки; остальное - ``None``."""
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) and number > 0.0 else None


def trip_ceiling_s(environ: Optional[Mapping[str, str]] = None) -> float:
    """Потолок срока поездки: переменная :data:`TRIP_CEILING_ENV` с положительным числом, иначе
    ``kn.TRIP_TOOL_CEILING_S``."""
    source = os.environ if environ is None else environ
    from_environment = _positive(source.get(TRIP_CEILING_ENV))
    return from_environment if from_environment is not None else float(kn.TRIP_TOOL_CEILING_S)


def trip_deadline_s(path_m: Optional[float], ceiling_s: float) -> float:
    """Срок поездки по длине пути: ``min(потолок, max(120 с, путь / 0.10 м/с + 15 с))``.

    ``path_m`` - путь до цели по обратной связи Nav2 (:func:`start_distance`); ``None`` - её ещё не было, срок прежний.
    """
    path = _positive(path_m)
    if path is None:
        return min(ceiling_s, TRIP_BASE_DEADLINE_S)
    return min(ceiling_s, max(TRIP_BASE_DEADLINE_S, path / TRIP_PACE_MPS + TRIP_PACE_MARGIN_S))


def start_distance(distances: Iterable[float]) -> Optional[float]:
    """Путь до цели в начале поездки по обратной связи Nav2: наибольший ``distance_remaining`` (первая обратная связь
    до расчёта пути бывает нулём), ``None`` - обратной связи не было."""
    seen = [float(d) for d in distances]
    return max(seen) if seen else None


def nav_data(kind: str, elapsed_s: Optional[float] = None, start_distance_m: Optional[float] = None) -> Dict[str, Any]:
    """Данные исхода навигации для фразы кода (``kn.NAV_TOOL_PHRASES``): вид исхода, а у успеха - как достигнута цель.

    Неуспех кладёт вид исхода и в ``reason``: по нему диалог берёт фразу отказа (``motion.rejected.<вид>``).
    """
    data: Dict[str, Any] = {kn.NAV_OUTCOME_FIELD: kind}
    if kind != NAV_SUCCEEDED:
        data["reason"] = kind
        return data
    # время не измерено - не «мгновенно»: «уже на точке» только по доказательству
    elapsed = float("inf") if elapsed_s is None else float(elapsed_s)
    data["elapsed_s"] = None if elapsed_s is None else round(elapsed, 3)
    data["start_distance_m"] = None if start_distance_m is None else round(start_distance_m, 3)
    data[kn.NAV_ARRIVAL_FIELD] = arrival_kind(elapsed, start_distance_m)
    return data


def classify_nav_status(status: Optional[int]) -> Outcome:
    """Статус ``GoalStatus`` из результата Nav2 → исход.

    Успех — строго ``STATUS_SUCCEEDED``. Всё остальное (в том числе
    ``None``, ``UNKNOWN``, ``EXECUTING``) — неуспех: «не доказано» значит «не доехал».
    """
    if status == GOAL_STATUS_SUCCEEDED:
        return nav_outcome(NAV_SUCCEEDED)
    if status == GOAL_STATUS_ABORTED:
        return nav_outcome(NAV_ABORTED)
    if status == GOAL_STATUS_CANCELED:
        return nav_outcome(NAV_CANCELED)
    return nav_outcome(NAV_UNKNOWN_STATUS, status)


def classify_service_call(
    *, ready: bool, completed: bool, response: Any, label: str, error: Optional[str] = None
) -> Outcome:
    """Итог вызова ROS-сервиса: нет сервиса / таймаут / пустой ответ / отказ / ok.

    ``response`` — то, что вернул ``future.result()``. Сервисы без поля
    ``success`` (``std_srvs/Empty``) считаются успешными, если ответ пришёл.
    Если у ответа есть ``success`` и он ложный — это отказ сервиса, причина
    берётся из ``message``. ``error`` — исключение будущего (если было).
    """
    if not ready:
        return Outcome(SVC_UNAVAILABLE, False, f"{label}: сервис недоступен")
    if not completed:
        return Outcome(SVC_TIMEOUT, False, f"{label}: таймаут ожидания ответа")
    if error:
        return Outcome(SVC_NO_RESPONSE, False, f"{label}: вызов завершился ошибкой ({error})")
    if response is None:
        return Outcome(SVC_NO_RESPONSE, False, f"{label}: пустой ответ сервиса")
    if getattr(response, "success", True) is False:
        reason = getattr(response, "message", "") or "без причины"
        return Outcome(SVC_ERROR, False, f"{label}: сервис вернул отказ ({reason})")
    return Outcome(SVC_OK, True)


def classify_cancel_response(response: Any) -> Outcome:
    """Ответ ``CancelGoal`` (отмена всех целей) → исход; успех только по ответу сервера.

    * ``ERROR_NONE`` и есть отменяемые цели — отмена принята сервером;
    * ``ERROR_NONE`` без целей, ``UNKNOWN_GOAL_ID``, ``GOAL_TERMINATING`` — отменять
      было нечего (цель уже завершилась или её не было): это успех, но другой —
      фраза «и так стою», а не «останавливаюсь»;
    * ``REJECTED`` и любой незнакомый код — сервер не принял отмену, это неуспех.

    Сбой самого вызова (нет сервиса, таймаут, пустой ответ) разбирает
    ``classify_service_call`` до этой функции.
    """
    code = getattr(response, "return_code", None)
    canceling = getattr(response, "goals_canceling", None)
    if code == CANCEL_ERROR_NONE and canceling:
        return Outcome(CANCEL_CONFIRMED, True, None, "Останавливаюсь")
    if code in (CANCEL_ERROR_NONE, CANCEL_ERROR_UNKNOWN_GOAL_ID, CANCEL_ERROR_GOAL_TERMINATING):
        return Outcome(CANCEL_NO_ACTIVE_GOAL, True, None, "Я и так стою: активной цели нет")
    return Outcome(
        CANCEL_REFUSED,
        False,
        f"Nav2 не принял отмену цели (код {code!r})",
        "Не уверен, что остановился: навигация не подтвердила отмену",
    )
