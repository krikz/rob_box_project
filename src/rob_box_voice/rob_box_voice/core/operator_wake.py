"""Фраза из микрофона шлема → ТАРС: слово вызова и фраза после одиночного «тарс» (#5891).

Чистый модуль (без ROS): ``stt_node._route_wake_result`` спрашивает :func:`route`, куда идёт фраза wake-потока шлема.

- В фразе слово вызова оператора и команда («тарс выведи логи») - команда ТАРС, слово вызова срезано.
- Одно слово вызова («тарс», фраза кончилась паузой): пустую команду супервизору не шлём (там это
  ``malformed_input: missing 'text' field``), а следующая фраза шлема в течение :data:`FOLLOWUP_S` идёт ТАРС и без
  слова вызова. Сеанс владельца 15.12.2026 15:51Z: «тарс» - пауза - команда, и команда терялась; владелец
  повторял её со словом вызова через 7-8 с.
- Ни того ни другого - фраза не ТАРС (разговор рядом, слово личности): не маршрутизируем, как раньше.
- Фраза в окне, которая повторяет речь робота (шлем рядом с роботом слышит его динамик: 15.12.2026 15:50:25Z
  «понял битбокс сочетаю прямо в аудитории когда доедем» - это сказал робот), командой ТАРС не становится и окно
  не закрывает (``echo_window.echo_of``).
"""

from __future__ import annotations

from typing import Any, NamedTuple, Optional, Sequence

from rob_box_voice.core.dialogue_text import has_wake_word, strip_wake_word
from rob_box_voice.core.echo_window import echo_of

#: Сколько секунд после одиночного слова вызова следующая фраза шлема идёт ТАРС без него.
FOLLOWUP_S = 8.0


class Routed(NamedTuple):
    """Решение по фразе: ``command`` - текст для ТАРС (``None`` - не слать), ``line`` - строка журнала
    ``stt_node``, ``woke`` - в фразе было слово вызова оператора."""

    command: Optional[str]
    line: str
    woke: bool


def route(node: Any, text: str, now: float, spoken: Sequence[Any] = ()) -> Routed:
    """Куда идёт фраза wake-потока шлема (см. модуль). Окно после одиночного слова вызова живёт на узле
    (``node._operator_followup_until``, часы ``now`` - монотонные); первая фраза человека его закрывает.
    ``spoken`` - реплики робота, звучавшие рядом (``SpeechJournal.sounded``): фраза-эхо их в окне не берётся."""
    words = node.operator_wake_words
    until = getattr(node, "_operator_followup_until", 0.0)
    if has_wake_word(text.lower(), words):
        command = strip_wake_word(text, words)
        node._operator_followup_until = 0.0 if command else now + FOLLOWUP_S
        if command:
            return Routed(command, f"(was {text[:40]!r})", True)
        return Routed(None, f"🎯 [wake] {text.strip()!r} без команды — следующая фраза шлема "
                            f"{FOLLOWUP_S:.0f} с идёт ТАРС (#5891)", True)
    if until and now <= until and echo_of(text, spoken) is not None:
        return Routed(None, f"🔁 [wake] в окне после слова вызова — речь робота, услышанная шлемом: {text[:40]!r}, "
                            "жду команду дальше (#5891)", False)
    if until and now <= until:
        node._operator_followup_until = 0.0
        return Routed(text.strip(), "(фраза после одиночного слова вызова, #5891)", False)
    return Routed(None, f"🔇 [wake] Нет operator-вейка в {text[:40]!r} — не маршрутизирую", False)


__all__ = ["FOLLOWUP_S", "Routed", "route"]
