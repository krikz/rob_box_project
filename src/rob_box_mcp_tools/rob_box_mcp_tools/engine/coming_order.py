"""Заказ, который ещё готовится и встанет на деку сам: хор, номер битбокса (rob_box_project#5542).

Робот обещал «через минуту-другую спою хором» и замолчал: на деке тихо или играет прежнее. «Стоп» в эту минуту гасить
было нечего — спетое вставало на деку, как только готово. Теперь о заказе знают владелец плеера
(``PlayerOwner.coming``) и его снимок (поле ``knowledge.MUSIC_PREPARING``), а стоп музыки заказ отменяет
(:meth:`ComingOrders.drop`). Начатое робот допевает и кладёт на полку: попросят снова — зазвучит сразу.
"""

from __future__ import annotations

import threading
from typing import Any, Callable, Dict, List

from rob_box_dialog.knowledge import MUSIC_PREPARING


class ComingOrder:
    """Один заказ. ``deck`` — где он встанет (``choir_order.OpenDeck``, ``gen_session.BridgeHold``); ``kept`` — запись
    ждут и помимо деки: её попросили прислать в чат."""

    def __init__(self, orders: "ComingOrders", title: str, deck: Any, kept: bool = False) -> None:
        self._orders, self._deck, self._kept = orders, deck, kept
        self.title = title
        self.wanted = True  # «стоп» снимает

    @property
    def awaited(self) -> bool:
        """Зазвучит сам, когда будет готов: не отменён, и деку под него не заняли другим."""
        return self.wanted and self._deck.on_deck()

    @property
    def needless(self) -> bool:
        """Отменён и никому не нужен: допевать его незачем."""
        return not (self.wanted or self._kept)

    def deliver(self, track_id: str, title: str = "", **length: float) -> bool:
        """Спет: встаёт на деку. ``False`` — его уже не ждут."""
        ours = self._deck.deliver(track_id, title, **length) if self.wanted else self.fail()
        self._orders.close(self)
        return bool(ours)

    def fail(self) -> bool:
        """Не вышел: дека дальше без него. ``True`` — его ещё ждали, и об отказе надо сказать."""
        ours = self._deck.fail()
        self._orders.close(self)
        return bool(ours) and self.wanted


class ComingOrders:
    """Заказы, которые готовятся: у хора и у битбокса исполнители свои, сразу могут идти оба. ``tell`` — опубликовать
    снимок плеера."""

    def __init__(self, tell: Callable[[], Any]) -> None:
        self._tell = tell
        self._lock = threading.Lock()
        self._orders: List[ComingOrder] = []

    def begin(self, title: str, deck: Any, kept: bool = False) -> ComingOrder:
        order = ComingOrder(self, title, deck, kept)
        with self._lock:
            self._orders.append(order)
        self._tell()
        return order

    def close(self, order: ComingOrder) -> None:
        """Больше не готовится."""
        with self._lock:
            known = order in self._orders
            self._orders = [other for other in self._orders if other is not order]
        if known:
            self._tell()

    def drop(self) -> bool:
        """Стоп: ни один заказ сам уже не зазвучит. ``True`` — было что отменять."""
        with self._lock:
            dropped, self._orders = self._orders, []
        awaited = any(order.awaited for order in dropped)
        for order in dropped:
            order.wanted = False
        if dropped:
            self._tell()
        return awaited

    @property
    def title(self) -> str:
        """Что зазвучит само, когда будет готово; ничего — пусто."""
        with self._lock:
            orders = list(self._orders)
        return next((order.title for order in reversed(orders) if order.awaited), "")

    def facts(self) -> Dict[str, str]:
        """Поле снимка плеера: диалог по нему понимает «стоп» в тишине."""
        title = self.title
        return {MUSIC_PREPARING: title} if title else {}


__all__ = ["ComingOrder", "ComingOrders"]
