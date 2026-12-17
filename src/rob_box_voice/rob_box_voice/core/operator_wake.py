"""Фраза из микрофона шлема → ТАРС: слово вызова и фраза после одиночного «тарс» (#5891).

Чистый модуль (без ROS): ``stt_node._route_wake_result`` спрашивает :func:`route`, куда идёт фраза wake-потока шлема.

- В фразе слово вызова оператора и команда («тарс выведи логи») - команда ТАРС, слово вызова срезано.
- Одно слово вызова («тарс», фраза кончилась паузой): пустую команду супервизору не шлём (там это
  ``malformed_input: missing 'text' field``), а следующая фраза шлема в течение :data:`FOLLOWUP_S` идёт ТАРС и без
  слова вызова. Сеанс владельца 15.12.2026 15:51Z: «тарс» - пауза - команда, и команда терялась; владелец
  повторял её со словом вызова через 7-8 с.
- Окно сверяется с началом голоса следующей фразы, а не с концом её распознавания (#6116, стенд HIL 17.12.2026
  10:49Z): «чарс» - и задание на 8,78 с, начатое через 0,6 с после открытия окна, распознанное ещё 2,77 с; к
  маршрутизации окно истекло, и задание ушло в «Нет operator-вейка». Доступ не шире: та же одна фраза после
  одиночного слова вызова, только длинная.
- Ни того ни другого - фраза не ТАРС (разговор рядом, слово личности): не маршрутизируем, как раньше.
- Фраза в окне, которая повторяет речь робота (шлем рядом с роботом слышит его динамик: 15.12.2026 15:50:25Z
  «понял битбокс сочетаю прямо в аудитории когда доедем» - это сказал робот), командой ТАРС не становится и окно
  не закрывает (``echo_window.echo_of``).
- Режим «наедине» (#5972): фраза без слова вызова идёт ТАРС, кроме эха. Сравнения слов мало: стенд 16.12.2026
  15:28-15:46Z - личность играла Бегемота, шлем слышал динамик, фильтр отсёк 24 фразы, а 17 искажённых STT
  («Hey there, chick.», «мира ашдамин», «собственной персоной год бегемота») ушли ТАРС как слова владельца, и ТАРС
  пять раз ответил динамиком робота. Поэтому без слова вызова не берётся и фраза, во время которой звучала речь
  робота (``during``), и фраза без русских букв (английский STT на шум и чужую речь); со словом вызова - берётся.
"""

from __future__ import annotations

import json
from typing import Any, NamedTuple, Optional, Sequence, Tuple

from rob_box_voice.core.dialogue_text import has_wake_word, strip_wake_word
from rob_box_voice.core.echo_window import echo_of

#: Сколько секунд после одиночного слова вызова следующая фраза шлема идёт ТАРС без него.
FOLLOWUP_S = 8.0
#: Тема режима «наедине» ТАРС (#5972, ``core.alone_feed.TARS_TOPIC``, издатель - супервизор): защёлкнутый JSON
#: ``{"on": bool, "until": unix_s | null}``. В режиме (до ``until`` по часам платы) каждая фраза шлема идёт ТАРС и без
#: слова вызова; режим включает и выключает сессия ТАРС («тарс, мы наедине» / «мы не одни» / 10 минут тишины).
ALONE_TOPIC = "/avatar/alone_mode"


class Routed(NamedTuple):
    """Решение по фразе: ``command`` - текст для ТАРС (``None`` - не слать), ``line`` - строка журнала
    ``stt_node``, ``woke`` - в фразе было слово вызова оператора."""

    command: Optional[str]
    line: str
    woke: bool


def on_alone_mode(node: Any, data: str) -> None:
    """Сообщение темы режима «наедине»: включён - срок ``until`` (unix-секунды) на узле, выключен или битое - 0."""
    try:
        payload = json.loads(data or "{}")
        until = float(payload.get("until") or 0.0) if payload.get("on") else 0.0
    except (ValueError, TypeError, AttributeError):
        until = 0.0
    node._operator_alone_until = until


def watch_alone_mode(node: Any) -> None:
    """Подписка узла на тему режима (защёлкнутая: режим, включённый до старта stt_node, виден сразу)."""
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: PLC0415
    from std_msgs.msg import String  # noqa: PLC0415

    latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node._operator_alone_until = 0.0
    node.create_subscription(String, ALONE_TOPIC, lambda msg: on_alone_mode(node, msg.data), latched)


def phrase_began(started: float, duration: float) -> Optional[float]:
    """Когда начался голос фразы шлема (монотонные часы ``stt_node``): сегмент приходит, когда фраза кончилась
    (``started`` - момент прихода), начало - на ``duration`` раньше. Прихода нет (0 - узел без фразы, тесты) -
    ``None``: окно после слова вызова сверяется с моментом маршрутизации, как до #6116."""
    return started - duration if started > 0 else None


def heard_during(journal: Any, started: float, duration: float, now: float) -> Tuple[Any, ...]:
    """Реплики робота, звучавшие во время фразы шлема и пока её распознавали (``SpeechJournal.sounded``): от начала
    фразы (сегмент приходит, когда она кончилась, - ``started`` минус ``duration``) до ``now``. Начала нет -
    окно :data:`FOLLOWUP_S`."""
    seconds = (now - started + duration) if started > 0 else FOLLOWUP_S
    return tuple(journal.sounded(seconds))


def _cyrillic(text: str) -> bool:
    """Есть ли во фразе русская буква: владелец говорит с ТАРС по-русски, английский STT - шум или чужая речь."""
    return any("а" <= char <= "я" or char == "ё" for char in text.lower())


def _unaddressed(text: str, during: Sequence[Any]) -> str:
    """Почему фраза «наедине» без слова вызова - не ТАРС (строка журнала), ``""`` - ТАРС: см. модуль."""
    if not _cyrillic(text):
        return f"🔇 [wake] наедине — без русских букв {text[:40]!r}: шум или чужая речь, не ТАРС (#5972)"
    if during:
        return (f"🔁 [wake] наедине — во время фразы звучала речь робота: {text[:40]!r}, без слова вызова "
                "не беру (#5972)")
    return ""


def _alone(node: Any, text: str, wall: Optional[float], spoken: Sequence[Any],
           during: Sequence[Any] = ()) -> Optional[Routed]:
    """Режим «наедине» (#5972): фраза шлема идёт ТАРС без слова вызова (слово, если есть, срезано); речь робота,
    услышанная шлемом, - нет, как и фраза без слова вызова под речь робота или без русских букв (:func:`_unaddressed`).
    Режима нет или срок вышел - ``None``, решает обычный маршрут."""
    until = getattr(node, "_operator_alone_until", 0.0)
    if wall is None or not until or wall > until:
        return None
    if echo_of(text, spoken) is not None:
        return Routed(None, f"🔁 [wake] наедине — речь робота, услышанная шлемом: {text[:40]!r} (#5972)", False)
    woke = has_wake_word(text.lower(), node.operator_wake_words)
    reason = "" if woke else _unaddressed(text, during)
    if reason:
        return Routed(None, reason, False)
    command = (strip_wake_word(text, node.operator_wake_words) if woke else text).strip()
    return Routed(command, "(наедине, без слова вызова — #5972)", woke) if command else None


def route(node: Any, text: str, now: float, spoken: Sequence[Any] = (), wall: Optional[float] = None,
          during: Sequence[Any] = (), began: Optional[float] = None) -> Routed:
    """Куда идёт фраза wake-потока шлема (см. модуль). Окно после одиночного слова вызова живёт на узле
    (``node._operator_followup_until``, часы ``now`` - монотонные); первая фраза человека его закрывает.
    ``spoken`` - реплики робота, звучавшие рядом (``SpeechJournal.sounded``): фраза-эхо их в окне не берётся.
    ``wall`` - часы платы (unix): по ним срок режима «наедине» (:func:`_alone`, тема :data:`ALONE_TOPIC`).
    ``during`` - реплики робота, звучавшие во время самой фразы (и пока её распознавали): «наедине» такая фраза без
    слова вызова - не ТАРС. ``began`` - когда начался голос фразы (:func:`phrase_began`, те же часы): с окном
    сверяется он (#6116); ``None`` - момент маршрутизации ``now``."""
    alone = _alone(node, text, wall, spoken, during)
    if alone is not None:
        return alone
    words = node.operator_wake_words
    until = getattr(node, "_operator_followup_until", 0.0)
    voiced = now if began is None else began
    if has_wake_word(text.lower(), words):
        command = strip_wake_word(text, words)
        node._operator_followup_until = 0.0 if command else now + FOLLOWUP_S
        if command:
            return Routed(command, f"(was {text[:40]!r})", True)
        return Routed(None, f"🎯 [wake] {text.strip()!r} без команды — следующая фраза шлема "
                            f"{FOLLOWUP_S:.0f} с идёт ТАРС (#5891)", True)
    if until and voiced <= until and echo_of(text, spoken) is not None:
        return Routed(None, f"🔁 [wake] в окне после слова вызова — речь робота, услышанная шлемом: {text[:40]!r}, "
                            "жду команду дальше (#5891)", False)
    if until and voiced <= until:
        node._operator_followup_until = 0.0
        return Routed(text.strip(), "(фраза после одиночного слова вызова, #5891)", False)
    return Routed(None, f"🔇 [wake] Нет operator-вейка в {text[:40]!r} — не маршрутизирую", False)


__all__ = ["ALONE_TOPIC", "FOLLOWUP_S", "Routed", "heard_during", "on_alone_mode", "phrase_began", "route",
           "watch_alone_mode"]
