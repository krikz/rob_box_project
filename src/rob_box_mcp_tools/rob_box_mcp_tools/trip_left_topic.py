"""Остаток пути идущей поездки темой ``/navigation/trip_left`` (ADR-0165 §9.5).

Робот в дороге должен знать, сколько ещё ехать: «далеко ещё?», «Ещё метров 15 — и столовая.». Число приносит обратная
связь Nav2, а держит её тул поездки, пока ждёт исхода; слова говорит ``dialog_node``. Сообщение и его смысл - в ядре
(``rob_box_dialog_host.trip_left``): остаток раз в секунду, ``null`` - поездка кончилась.

Первым идёт «поехал»: цель принята, и до неё есть путь. По нему диалог говорит «Еду к точке холл.», а не ждёт три
секунды, не откажет ли тул.
"""

from __future__ import annotations

from typing import Any, Callable, Optional

from .base import shared_publisher

TOPIC = "/navigation/trip_left"
#: «Поехал» новой поездки и конец вытесненной приходят разом: очередь в одно сообщение потеряла бы первое.
DEPTH = 5


def teller(node: Any) -> Callable[..., None]:
    """Кому сказать остаток пути (``tell(12.3)``, ``tell(None)`` - кончилась) и начало поездки
    (``tell(None, started=True)``): издатель темы на узле тулов, один на все поездки. Нет ``std_msgs`` (CI без ROS) -
    темы нет. Тема - подсказка диалогу: её сбой поездку не роняет."""
    try:
        from std_msgs.msg import String  # noqa: PLC0415 - ROS-типы только в рантайме узла
    except ImportError:
        return lambda left_m, started=False: None
    from rob_box_dialog_host import trip_left  # noqa: PLC0415 - ядро: контракт темы

    publisher = shared_publisher(node, String, TOPIC, DEPTH)

    def tell(left_m: Optional[float], started: bool = False) -> None:
        message = String()
        message.data = trip_left.payload(left_m, started)
        try:
            publisher.publish(message)
        except Exception as exc:  # noqa: BLE001 - узел гасят посреди поездки
            node.get_logger().warning(f"остаток пути не ушёл в {TOPIC}: {exc}")

    return tell
