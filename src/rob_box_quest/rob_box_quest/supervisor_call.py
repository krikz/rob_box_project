"""Вызов ``/supervisor/execute`` из узла консоли и разбор ответа — без зависимостей от ROS.

Команды консоли «взять руль», «отпустить руль», «сменить режим» идут супервизору сервисом ``ExecuteCommand``
(ADR-0051 §2.1); супервизор передаёт их арбитру. Узел обязан дождаться ответа и отдать клиенту настоящий исход.

До #5594 ответа не получал никто. Узел планировал корутину на цикл asyncio текущего потока и 50 мс ждал её
результат в том же потоке: пока поток ждал, корутина начаться не могла. Срок выходил на каждом вызове, клиент
получал отказ с пустой причиной, а сам запрос уходил супервизору уже после отказа.

Модуль не импортирует rclpy: запрос и клиент приходят готовыми, поэтому ожидание и разбор проверяются тестами
на машине без ROS.
"""

from __future__ import annotations

import threading
from typing import Any, Callable, Optional

# Сколько узел консоли ждёт ответ супервизора на команду. Супервизор сам ждёт арбитр до 0,3 с
# (``ARBITER_REPLY_TIMEOUT_S`` в supervisor_node). Срок покрывает это ожидание и путь запроса и ответа,
# в том числе через линк площадки (ADR-0178).
SUPERVISOR_EXECUTE_TIMEOUT_S: float = 0.8

# Имя службы — для журнала.
SUPERVISOR_SERVICE: str = "/supervisor/execute"

# Причина отказа, когда служба супервизора узлу не видна (#5817): клиент по ней пишет «руль недоступен».
SUPERVISOR_SERVICE_UNAVAILABLE: str = "supervisor_service_unavailable"


def service_visible(client: Any) -> Optional[bool]:
    """Видна ли служба клиенту сервиса по графу ROS. ``None`` — спросить нечем.

    ``Client.service_is_ready()`` смотрит на объявления службы, дошедшие до этого узла. У консоли площадки они
    идут через шлюз и могут не дойти при живых темах (#5772). Ответ не логического типа (клиент-подмена в тестах,
    исключение графа) знанием не считается.
    """
    probe = getattr(client, "service_is_ready", None)
    if not callable(probe):
        return None
    try:
        ready = probe()
    except Exception:  # noqa: BLE001 — узел закрывается или граф недоступен: это «не знаю», а не «нет»
        return None
    return ready if isinstance(ready, bool) else None


def report_service_visibility(
    watch: Any, client: Any, robot_heard: bool, status: Any, logger: Any, now: float, service: str = SUPERVISOR_SERVICE
) -> None:
    """Раз в секунду: видна ли узлу служба ``/supervisor/execute`` (#5817).

    Руль и режимы идут этой службой. У консоли площадки её объявление приходит через шлюз и может не дойти при
    живых темах (#5772): робот «на связи», руль «свободен», а взять его нельзя. Итог проверки уходит оператору в
    ``robot_status.supervisor_service``, перемена — в журнал узла. Правило — ``core.service_watch.ServiceWatch``.

    ``robot_heard`` — арбитр слышен: его молчание уже показано как «робот не отвечает» (#5621); на роботе срока
    свежести нет, и он «слышен» всегда.
    """
    event = watch.observe(service_visible(client), robot_heard, now)
    status.set_supervisor_service(watch.state)
    if event is None:
        return
    if event.kind == "lost":
        logger.warning(
            f"quest: служба {service} узлу не видна {event.missing_s:.0f} с, а арбитр слышен: руль и режимы с мостика "
            "не работают. Проверка и лечение — docs/runbooks/quest-site-probe.md, раздел 3.8 (#5772)"
        )
    else:
        logger.info(f"quest: служба {service} снова видна (не была видна {event.missing_s:.0f} с)")


def execute_response_to_dict(response: Any) -> dict:
    """``ExecuteCommand.Response`` → dict для сервера WebSocket.

    ``response.response`` — вложенный ``Response.msg`` с полями ``accepted``, ``applied``, ``reason``, ``held_by``,
    ``actual_mode``, ``contacted_service`` (``rob_box_supervisor_msgs/msg/Response.msg``).

    Ключи результата:

    * ``applied`` — команда дошла до владельца (арбитра) и разобрана;
    * ``granted`` — команда исполнена: ``accepted`` и ``applied``. Заявку на руль, которую арбитр разобрал
      и отклонил («держит другой»), фасад отдаёт как ``applied=True, accepted=False``; по одному ``applied``
      отказ выглядел бы выдачей (#5594);
    * ``success`` — то же, что ``granted``;
    * ``reason``, ``held_by``, ``mode`` (из ``actual_mode``), ``contacted_service`` — как в ответе.
    """
    outer = getattr(response, "response", response)
    applied = bool(getattr(outer, "applied", False))
    granted = applied and bool(getattr(outer, "accepted", False))
    return {
        "success": granted,
        "applied": applied,
        "granted": granted,
        "reason": _text(getattr(outer, "reason", "")),
        "held_by": _text(getattr(outer, "held_by", "")),
        "mode": _text(getattr(outer, "actual_mode", "")),
        "contacted_service": _text(getattr(outer, "contacted_service", "")),
    }


def call_supervisor(
    client: Any,
    request: Any,
    service_name: str,
    *,
    warn: Callable[[str], None],
    timeout_s: Optional[float] = None,
) -> dict:
    """Отправить ``request`` клиентом сервиса ``client`` и дождаться ответа не дольше срока.

    Блокирует вызвавший поток, поэтому зовётся из рабочего потока сервера WebSocket, а не из его цикла. Ответ
    сервиса разбирает исполнитель rclpy в потоке ``rclpy.spin`` и ставит запросу результат; здесь ждём событие
    готовности. Отказ любого вида возвращается словарём с причиной, а не исключением:

    * ``supervisor_service_unavailable:<имя>`` — служба узлу не видна: запрос не отправляется, ответа ждать
      не от кого (#5817);
    * ``supervisor_service_timeout:<имя>`` — ответа нет за срок (запрос из ожидающих у клиента убирается);
    * ``supervisor_service_failed:<имя>:<класс>: <текст>`` — вызов или разбор ответа подняли исключение.
    """
    wait_s = SUPERVISOR_EXECUTE_TIMEOUT_S if timeout_s is None else timeout_s
    if service_visible(client) is False:
        warn(f"supervisor_execute:{service_name}: служба узлу не видна, запрос не отправлен")
        return _refusal(f"{SUPERVISOR_SERVICE_UNAVAILABLE}:{service_name}")
    try:
        future = client.call_async(request)
        if not future.done():
            answered = threading.Event()
            future.add_done_callback(lambda _future: answered.set())
            if not answered.wait(wait_s):
                # Ответ после срока никому не нужен: без этого запрос остался бы у клиента навсегда.
                forget = getattr(client, "remove_pending_request", None)
                if callable(forget):
                    forget(future)
                warn(f"supervisor_execute:{service_name}: нет ответа за {wait_s:g} с")
                return _refusal(f"supervisor_service_timeout:{service_name}")
        return execute_response_to_dict(future.result())
    except Exception as exc:  # noqa: BLE001 — отказ сервиса не должен ронять обработчик команды
        cause = f"{type(exc).__name__}: {exc}"
        warn(f"supervisor_execute:{service_name} failed: {cause}")
        return _refusal(f"supervisor_service_failed:{service_name}:{cause}")


def _refusal(reason: str) -> dict:
    return {"applied": False, "granted": False, "reason": reason}


def _text(value: Any) -> str:
    """Строковое поле ответа; у подмены без поля (MagicMock) — пустая строка, а не её repr."""
    return value if isinstance(value, str) else ""
