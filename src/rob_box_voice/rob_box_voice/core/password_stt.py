"""Пароль-отзыв (#6706): русский STT не расслышал «emerge» — та же запись ещё раз по-английски.

Журнал робота 23.12.2026, 15:07–15:12 UTC: владелец сказал «emerge» восемь раз. Два раза робот ответил, два раза Yandex
написал «элерович» и «эльрович», а четыре раза оба прохода вернули пусто при громком звуке (−26…−32 dBFS): слово
английское, а в белом списке языков один ``ru-RU``. Поэтому короткая запись с ReSpeaker, на которую Yandex ответил
«пусто» или почти паролем (``call_response.near_password``), уходит ему ещё раз с ``en-US`` — один проход
``FULL_DATA``, около 0,3 с.

Английский ответ годится только как пароль, иначе остаётся русский итог: по-русски пусто выходит и на шум, музыку, чужую
речь (около 150 фраз в сутки), и английские догадки о них в диалог попасть не должны. Текст реплики — само слово-пароль,
а не то, как его записал STT («emergy»): собственные «Emerge!» и «Unfold!» робота эхо-окно узнаёт по словам. Гипотезы и
тег голоса фразы — от русского захода.

Без ROS: узел приходит снаружи, правила проверяются юнит-тестами.
"""

from __future__ import annotations

from typing import Any, Optional, Sequence, Tuple

from rob_box_voice.core import yandex_phases
from rob_box_voice.core.call_response import near_password, password_of

#: Язык второго захода и провайдер, который его умеет (Vosk в образе — только русский).
ENGLISH = "en-US"
PROVIDER = "yandex"
#: Запись длиннее — не пароль, секунд. Одно слово с предзаписью и хвостом тишины — 4,6–5,1 с (журнал 23.12).
MAX_PHRASE_S = 5.5
_BYTES_PER_SAMPLE = 2
#: Что проход Yandex меняет на узле: порядок проходов диалога, гипотезы и тег голоса фразы.
_NODE_STATE = ("yandex_phase_order", "_last_hypotheses", "_last_speaker_tag")


def worth_asking(text: Optional[str], attempts: Sequence[Any], audio_s: float) -> bool:
    """Слушать ли по-английски: запись короткая, ответил сам Yandex, и слов нет либо они лишь похожи на пароль."""
    if audio_s > MAX_PHRASE_S or not attempts or attempts[-1].provider != PROVIDER:
        return False
    return near_password(text) if text else attempts[-1].reason == "empty"


def recognize(node: Any, audio_bytes: bytes) -> Tuple[Optional[str], list]:
    """Фраза ReSpeaker: цепочка диалога, а если пароль мог потеряться — ещё один проход по-английски."""
    text, attempts = node._recognize_with_fallback(audio_bytes)
    if not worth_asking(text, attempts, len(audio_bytes) / (_BYTES_PER_SAMPLE * node.sample_rate)):
        return text, attempts
    heard, extra = _in_english(node, audio_bytes)
    word = password_of(heard or "")
    node.get_logger().info(f"🔑 [пароль #6706] ru-RU: {text!r}, {ENGLISH}: {heard!r} → {word or 'не пароль'}")
    return (word, [*attempts, *extra]) if word else (text, attempts)


def _in_english(node: Any, audio_bytes: bytes) -> Tuple[Optional[str], list]:
    """Та же запись Yandex с ``en-US`` одним проходом ``FULL_DATA``; состояние узла (:data:`_NODE_STATE`) — как было."""
    from rob_box_voice.stt_node import _run_recognition  # noqa: PLC0415 — stt_node сам импортирует этот модуль

    kept = {name: getattr(node, name, None) for name in _NODE_STATE}
    node.yandex_phase_order = (yandex_phases.FULL_DATA,)
    try:
        return _run_recognition(node, audio_bytes, yandex_language=ENGLISH, only=(PROVIDER,), fallback_on_empty=False)
    finally:
        for name, value in kept.items():
            setattr(node, name, value)
