"""О каком звуке робот скажет сам, без просьбы (#7610).

Дома звуков много, и лай со стуком люди слышат сами: о них робот скажет, только если просили (``later``, ADR-0182).
Сам он говорит о четырёх:

* писк не умолкает полминуты - похоже на датчик дыма. Вслух и хозяину в чат, есть кто рядом или нет. Микроволновка пищит
  меньше, а будильник от датчика ухо не отличает - поэтому робот просит проверить, а не кричит «пожар»;
* разбилось стекло, а рядом давно никого - в чат. При людях посуда звенит весь день;
* вода льётся десять минут, а рядом давно никого - в чат;
* что-то пикает раз в полминуты, ровно (``chirp``): у датчика дыма садится батарейка. Он пищит неделями, спешить некуда:
  робот скажет днём, раз в сутки, вслух - только если рядом кто-то есть.

Об остальных - не чаще раза в полчаса. Что ухо путает и чего не слышит - ``docs/dialog/sound_tags.md``: молчание робота не
значит, что всё спокойно. Чистый модуль: звуки, часы и давно ли рядом никого - от хоста (``meet_feed``).
"""

from __future__ import annotations

import json
import math
from typing import Dict, Iterable, List, NamedTuple, Tuple

from rob_box_dialog.later_events import LEFT_S

#: Тему слушает бот: он пишет хозяину, как о батарее (``/battery/notice``), а по имени звука ставит кнопку
#: (``rob_box_telegram.notice``): «найди и пришли снимок».
TOPIC = "/audio/notice"
#: Не слышно дольше - звук кончился, с. Ухо говорит раз в пять секунд и один раз может промолчать.
GAP_S = 20.0
#: Об одном и том же - не чаще, с; о том, что не к спеху, - раз в сутки и днём: с какого часа и по какой.
AGAIN_S, CALM_AGAIN_S = 1800.0, 86400.0
DAY = range(9, 22)


class Notice(NamedTuple):
    """Что сказать: ``spoken`` вслух (пусто - молчать), ``written`` - хозяину в чат; ``sound`` - о каком звуке."""

    spoken: str
    written: str
    sound: str = ""

    def wire(self) -> str:
        """Строка темы :data:`TOPIC`."""
        return json.dumps({"text": self.written, "sound": self.sound}, ensure_ascii=False)


class _Rule(NamedTuple):
    """``lasts`` - сколько звук должен тянуться, с; ``alone`` - только если рядом давно никого; ``calm`` - не к спеху."""

    lasts: float
    alone: bool
    notice: Notice
    calm: bool = False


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
    "chirp": _Rule(
        0.0,
        False,
        Notice(
            "Что-то коротко пикает, раз за разом. Похоже, у датчика дыма садится батарейка.",
            "🔋 Что-то коротко пикает, раз за разом. Похоже, у датчика дыма садится батарейка.",
        ),
        calm=True,
    ),
}
NOBODY = " Рядом со мной никого."


class SoundAlarm:
    """Помнит, что сколько тянется и о чём уже сказано."""

    def __init__(self) -> None:
        self._heard: Dict[str, Tuple[float, float]] = {}  # звук: с какой секунды и по какую
        self._told: Dict[str, float] = {}

    def heard(self, sounds: Iterable[str], alone_s: float, now: float, hour: int = 12) -> List[Notice]:
        """Что прозвучало только что, сколько секунд рядом никого (не известно - 0), который час - и о чём пора сказать."""
        found = []
        for name in sounds:
            rule = RULES.get(name)
            if rule is None:
                continue
            began, last = self._heard.get(name, (now, now))
            began = began if now - last <= GAP_S else now
            self._heard[name] = (began, now)
            alone = alone_s >= LEFT_S
            if now - began < rule.lasts or rule.alone and not alone or not self._in_time(name, rule, now, hour):
                continue
            self._told[name] = now
            found.append(_told(rule, name, alone))
        return found

    def _in_time(self, name: str, rule: _Rule, now: float, hour: int) -> bool:
        """Не говорил ли об этом недавно, а что не к спеху - ещё и не ночь ли."""
        told = self._told.get(name, -math.inf)
        return now - told >= (CALM_AGAIN_S if rule.calm else AGAIN_S) and (not rule.calm or hour in DAY)


def _told(rule: _Rule, name: str, alone: bool) -> Notice:
    """Что сказать. Никого рядом - вслух о том, что не к спеху, незачем, а в чате это и не важно."""
    if rule.calm:
        return rule.notice._replace(spoken="" if alone else rule.notice.spoken, sound=name)
    return rule.notice._replace(written=f"{rule.notice.written}{NOBODY if alone else ''}", sound=name)


__all__ = ["AGAIN_S", "CALM_AGAIN_S", "DAY", "GAP_S", "Notice", "RULES", "SoundAlarm", "TOPIC"]
