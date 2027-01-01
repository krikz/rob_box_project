"""О каком звуке робот скажет сам, без просьбы (#7610).

Дома звуков много, и лай со стуком люди слышат сами: о них робот скажет, только если просили (``later``, ADR-0182).
Сам он говорит о трёх:

* писк не умолкает полминуты - похоже на датчик дыма. Вслух и хозяину в чат, есть кто рядом или нет. Микроволновка пищит
  меньше, а будильник от датчика ухо не отличает - поэтому робот просит проверить, а не кричит «пожар»;
* разбилось стекло, а рядом давно никого - в чат. При людях посуда звенит весь день;
* вода льётся десять минут, а рядом давно никого - в чат.

О каждом - не чаще раза в полчаса. Что ухо путает и чего не слышит - ``docs/dialog/sound_tags.md``: молчание робота не
значит, что всё спокойно. Чистый модуль: звуки, часы и давно ли рядом никого - от хоста (``meet_feed``).
"""

from __future__ import annotations

import json
from typing import Dict, Iterable, List, NamedTuple, Tuple

from rob_box_dialog.later_events import LEFT_S

#: Тему слушает бот: он пишет хозяину, как о батарее (``/battery/notice``), а по имени звука ставит кнопку
#: (``rob_box_telegram.notice``): «найди и пришли снимок».
TOPIC = "/audio/notice"
#: Не слышно дольше - звук кончился, с. Ухо говорит раз в пять секунд и один раз может промолчать.
GAP_S = 20.0
#: Об одном и том же - не чаще, с.
AGAIN_S = 1800.0


class Notice(NamedTuple):
    """Что сказать: ``spoken`` вслух (пусто - молчать), ``written`` - хозяину в чат; ``sound`` - о каком звуке."""

    spoken: str
    written: str
    sound: str = ""

    def wire(self) -> str:
        """Строка темы :data:`TOPIC`."""
        return json.dumps({"text": self.written, "sound": self.sound}, ensure_ascii=False)


class _Rule(NamedTuple):
    """``lasts`` - сколько звук должен тянуться, с; ``alone`` - только если рядом давно никого."""

    lasts: float
    alone: bool
    notice: Notice


RULES: Dict[str, _Rule] = {
    "alarm": _Rule(
        30.0,
        False,
        Notice(
            "Что-то пищит и не умолкает. Проверьте, не датчик ли дыма.",
            "🔔 Уже полминуты что-то пищит и не умолкает. Проверьте, не датчик ли дыма.",
        ),
    ),
    "glass": _Rule(0.0, True, Notice("", "🔔 Кажется, разбилось стекло.")),
    "water": _Rule(600.0, True, Notice("", "💧 Уже десять минут льётся вода. Кран закрыт?")),
}
NOBODY = " Рядом со мной никого."


class SoundAlarm:
    """Помнит, что сколько тянется и о чём уже сказано."""

    def __init__(self) -> None:
        self._heard: Dict[str, Tuple[float, float]] = {}  # звук: с какой секунды и по какую
        self._told: Dict[str, float] = {}

    def heard(self, sounds: Iterable[str], alone_s: float, now: float) -> List[Notice]:
        """Что прозвучало только что, сколько секунд рядом никого (не известно - 0) - и о чём пора сказать."""
        found = []
        for name in sounds:
            rule = RULES.get(name)
            if rule is None:
                continue
            began, last = self._heard.get(name, (now, now))
            began = began if now - last <= GAP_S else now
            self._heard[name] = (began, now)
            alone, told = alone_s >= LEFT_S, self._told.get(name)
            if now - began < rule.lasts or rule.alone and not alone or told is not None and now - told < AGAIN_S:
                continue
            self._told[name] = now
            written = f"{rule.notice.written}{NOBODY if alone else ''}"
            found.append(rule.notice._replace(written=written, sound=name))
        return found


__all__ = ["AGAIN_S", "GAP_S", "Notice", "RULES", "SoundAlarm", "TOPIC"]
