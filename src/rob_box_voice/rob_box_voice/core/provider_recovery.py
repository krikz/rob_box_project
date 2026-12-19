"""Конец окна «провайдер мёртв» объявляется в ``/voice/tts/provider_state`` (#5851).

``tts_node`` объявлял фактического провайдера при старте, при отметке «мёртв» (``provider_dead``) и после синтеза
(``synthesis_ok``), а конец окна - никак. Снимок хода (``tts_context``) и каталог голосов до следующей реплики видели
запасного провайдера, хотя следующая реплика шла уже через основной. Робот 15.12.2026 в 08:31Z ответил «Говорю
голосом Антон, через Яндекс.» голосом MiniMax: окно MiniMax кончилось в 07:55:54, объявления не было 35 минут.

Сторож раз в :data:`PERIOD_S` смотрит на фактического провайдера узла (``_effective_provider``: первый живой в
цепочке). Живым стал провайдер раньше по той же цепочке - объявление :data:`PROVIDER_RECOVERED` с голосом робота у
этого провайдера (выбор владельца голоса, ``robot_voice_of``). Ухудшение объявляет сам ``_mark_provider_dead``, смену
цепочки - выбор провайдера или голоса; сторож их только запоминает.

Функции модуля, а не методы узла: ``TTSNode`` не растёт (class_budget, ADR-0145).
"""

from __future__ import annotations

from typing import Any, Optional, Tuple

from rob_box_dialog_host.tts_voice_registry import default_voice_for

from .voice_owner import robot_voice_of

#: Причина ``/voice/tts/provider_state``: кончилось окно «мёртв» у провайдера раньше по цепочке.
PROVIDER_RECOVERED = "provider_recovered"
#: Как часто сторож смотрит на цепочку, с: окно «мёртв» не короче 30 с, объявление - не позже двух секунд после.
PERIOD_S = 2.0


class RecoveryWatch:
    """Цепочка и фактический провайдер с прошлого взгляда; :meth:`tick` объявляет возврат провайдера."""

    def __init__(self, node: Any) -> None:
        self._node = node
        self._chain, self._sounding = self._look()

    def _look(self) -> Tuple[Tuple[str, ...], Optional[str]]:
        return tuple(getattr(self._node, "provider_chain", None) or ()), self._node._effective_provider()

    def tick(self) -> Optional[str]:
        """Один взгляд. Объявил возврат - вернуть провайдера, иначе ``None``."""
        chain, sounding = self._look()
        chain_before, sounding_before = self._chain, self._sounding
        self._chain, self._sounding = chain, sounding
        if chain != chain_before or not recovered(chain, sounding_before, sounding):
            return None
        voice = robot_voice_of(self._node, sounding, default_voice_for(sounding))
        self._node._publish_provider_state(PROVIDER_RECOVERED, provider=sounding, voice=voice)
        return sounding


def recovered(chain: Tuple[str, ...], before: Optional[str], now: Optional[str]) -> bool:
    """Живым стал провайдер раньше прежнего по той же цепочке."""
    return before in chain and now in chain and chain.index(now) < chain.index(before)


def attach_recovery_watch(node: Any, period_s: float = PERIOD_S) -> RecoveryWatch:
    """Сторож на таймере узла. Ошибка взгляда пишется в журнал и не роняет узел: это объявление, не синтез."""
    watch = RecoveryWatch(node)

    def tick() -> None:
        try:
            watch.tick()
        except Exception as exc:  # noqa: BLE001 - сторож объявлений не должен ронять tts_node
            node.get_logger().warning(f"⚠️ [issue 5851] сторож возврата провайдера: {type(exc).__name__}: {exc}")

    node.create_timer(period_s, tick)
    return watch
