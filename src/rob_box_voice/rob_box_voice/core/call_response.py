"""Пароль-отзыв без вейка (#6706): на «emerge» робот отвечает «Unfold!», на «unfold» — «Emerge!».

Просьба владельца 21.12.2026: игра без вейка, ответ сразу, без модели. STT русский и пишет английские слова кириллицей
как придётся — журнал робота: «анфолт», «эллердж анфол», «имерч», «и марч». Поэтому слово сравнивается по звучанию:
кириллица переводится в латинскую транскрипцию (:func:`phonetic`) и сверяется с формами пароля по расстоянию
Левенштейна (:data:`MAX_DISTANCE` от длины). «Emerge» STT ещё и рвёт на два слова («и марч») — первая гласная,
записанная союзом, приклеивается обратно — или подменяет обычными словами («и ночь», «иначе»): такие искажения
записаны поимённо, как их показал журнал (:data:`_KNOWN`; просьба владельца 23.12.2026: «глянь, что он слышит на
эмердж, и пропиши это»).

Срабатывает только фраза-пароль: один пароль, пара паролей («эмёрдж анфолд» — по первому) или пароль после вейка.
Посреди обычной фразы — нет. Своё эхо: сказав «Unfold!», робот :data:`ECHO_S` секунд не отвечает на «unfold» —
сверка эха в ``stt_node`` сравнивает слова текстом, а латиница ответа и кириллица распознанного не совпадут.

Хост — ``dialog_node``: :func:`guard` оборачивает подписку ``/voice/stt/utterance``; голос с ReSpeaker, не при
удержании оператором. Без ROS: чистые функции, проверяются юнит-тестами.
"""

from __future__ import annotations

import re
import time
from typing import Any, Callable, Optional, Sequence

from rob_box_dialog.address import log_label
from rob_box_dialog.words import strip_wake_word, wake_addresses

EMERGE = "emerge"
UNFOLD = "unfold"
#: Что робот отвечает на пароль.
REPLY = {EMERGE: "Unfold!", UNFOLD: "Emerge!"}
#: Какое слово робот произносит в ответ на пароль — его эхо и глушится :data:`ECHO_S` секунд.
_SAID = {EMERGE: UNFOLD, UNFOLD: EMERGE}
#: Сколько секунд после своего ответа не отвечать на то же слово: это эхо робота в микрофоне.
ECHO_S = 6.0
#: Порог нечёткого сравнения: правок Левенштейна не больше этой доли от длины более длинного слова.
MAX_DISTANCE = 0.34
#: Как пароль может звучать: латиница — как пишется, кириллица — транскрипцией :func:`phonetic`
#: («эмердж», «имердж», «эмерж» → ``emerdzh``, ``imerdzh``, ``emerzh``; «анфолд» → ``anfold``).
_FORMS = {
    EMERGE: ("emerge", "emerdzh", "imerdzh", "emerzh"),
    UNFOLD: ("unfold", "anfold"),
}
#: Как STT записал пароль в журнале робота, если до :data:`_FORMS` запись не дотягивает: правок не больше
#: :data:`HEARD_EDITS` («имерч», «и марч», «илерч» — да, «и мера», «и речь» — нет).
_HEARD = {EMERGE: ("imerch",)}
HEARD_EDITS = 1
#: Искажения STT, далёкие по звучанию, но услышанные на паролях (журнал робота 21.12 и 23.12.2026). Пароль — только
#: такая фраза целиком (или половина пары): «и ночь» посреди разговора — обычные слова.
_KNOWN = {
    "эмирович": EMERGE,
    "иначе": EMERGE,
    "или орч": EMERGE,
    "и мне ночь": EMERGE,
    "и ночь": EMERGE,
    "не ночь": EMERGE,
    "леч": EMERGE,
    "анхуолт": UNFOLD,
}
#: Первая гласная «emerge», которую STT отрывает отдельным словом: «и марч», «э мердж».
_TORN_VOWELS = frozenset("иэ")
#: Самое длинное искажение одного пароля, слов.
_LONGEST = max(len(phrase.split()) for phrase in _KNOWN)
#: Источник голоса робота (``Utterance.SOURCE_RESPEAKER``); чат и шлем игру не ведут.
_SOURCE_RESPEAKER = "respeaker"
#: Кадр сессии «оператор держит личность» (``rob_box_dialog.address`` — ``HELD``).
_HOLD_SCENE = "OperatorHold"

_CYRILLIC = {
    "а": "a", "б": "b", "в": "v", "г": "g", "д": "d", "е": "e", "ё": "e", "ж": "zh", "з": "z", "и": "i",
    "й": "i", "к": "k", "л": "l", "м": "m", "н": "n", "о": "o", "п": "p", "р": "r", "с": "s", "т": "t",
    "у": "u", "ф": "f", "х": "h", "ц": "ts", "ч": "ch", "ш": "sh", "щ": "sch", "ъ": "", "ы": "y", "ь": "",
    "э": "e", "ю": "yu", "я": "ya",
}
_WORD = re.compile(r"[a-zа-яё]+")


def phonetic(word: str) -> str:
    """Слово латиницей: кириллица — транскрипцией, латиница — как есть (только буквы, нижний регистр)."""
    return "".join(_CYRILLIC.get(char, char) for char in word.lower() if char.isalpha())


def _distance(left: str, right: str) -> int:
    """Расстояние Левенштейна."""
    previous = list(range(len(right) + 1))
    for row, left_char in enumerate(left, start=1):
        current = [row]
        for column, right_char in enumerate(right, start=1):
            substitution = previous[column - 1] + (left_char != right_char)
            current.append(min(previous[column] + 1, current[column - 1] + 1, substitution))
        previous = current
    return previous[-1]


def word_of(token: str) -> Optional[str]:
    """Какой пароль это слово (``EMERGE``/``UNFOLD``) по звучанию или ``None``."""
    key = phonetic(token)
    if not key:
        return None
    for word, forms in _HEARD.items():
        if any(_distance(key, form) <= HEARD_EDITS for form in forms):
            return word
    best = min(
        ((_distance(key, form) / max(len(key), len(form)), word) for word, forms in _FORMS.items() for form in forms),
        key=lambda item: item[0],
    )
    return best[1] if best[0] <= MAX_DISTANCE else None


def _one_password(tokens: Sequence[str]) -> Optional[str]:
    """Пароль, записанный этими словами целиком: известное искажение, слово по звучанию или слово с оторванной первой
    гласной («и марч»)."""
    known = _KNOWN.get(" ".join(tokens).replace("ё", "е"))
    if known is not None:
        return known
    if len(tokens) == 1:
        return word_of(tokens[0])
    if len(tokens) == 2 and tokens[0] in _TORN_VOWELS:
        return word_of("".join(tokens))
    return None


def password_of(text: str, wake_words: Sequence[str] = ()) -> Optional[str]:
    """Пароль фразы: один пароль, пара паролей (по первому) или пароль после вейка; иначе ``None``."""
    rest = strip_wake_word(text, wake_words) if wake_addresses(text, wake_words) else text
    tokens = _WORD.findall((rest or "").lower())
    if not 1 <= len(tokens) <= 2 * _LONGEST:
        return None
    whole = _one_password(tokens)
    if whole is not None:
        return whole
    for cut in range(1, len(tokens)):
        first, second = _one_password(tokens[:cut]), _one_password(tokens[cut:])
        if first is not None and second is not None:
            return first
    return None


class CallResponse:
    """Ответ на пароль с защитой от своего эха (:data:`ECHO_S`)."""

    def __init__(self, wake_words: Callable[[], Sequence[str]] = tuple, clock: Callable[[], float] = time.monotonic):
        self._wake_words = wake_words
        self._clock = clock
        self._echo_word: Optional[str] = None
        self._echo_until = 0.0

    def answer(self, text: str) -> Optional[str]:
        """Что ответить на фразу или ``None`` (не пароль или эхо своего ответа)."""
        word = password_of(text, self._wake_words())
        if word is None:
            return None
        now = self._clock()
        if word == self._echo_word and now < self._echo_until:
            return None
        self._echo_word = _SAID[word]
        self._echo_until = now + ECHO_S
        return REPLY[word]


def guard(node: Any, handler: Callable[[Any], None], responder: Optional[CallResponse] = None) -> Callable[[Any], None]:
    """Обёртка подписки реплик ``dialog_node``: пароль с ReSpeaker (не при удержании оператором) — ответ кода речью
    личности; всё остальное — дальше, в ``handler`` (адресация, бэклог, ход)."""
    responder = responder or CallResponse(lambda: getattr(node, "_wake", ()))

    def on_utterance(msg: Any) -> None:
        reply = responder.answer(msg.text) if _voice(msg) and not _held(node) else None
        if reply is None:
            handler(msg)
            return
        node.get_logger().info(f"🎤 STT: {log_label(msg)}")
        node.get_logger().info(f"🔑 [пароль #6706] «{msg.text}» → «{reply}»")
        node._ports.say("", node._session.snapshot.epoch, reply)

    return on_utterance


def _voice(msg: Any) -> bool:
    return getattr(msg, "source", "") == _SOURCE_RESPEAKER


def _held(node: Any) -> bool:
    return node._session.snapshot.top(_HOLD_SCENE) is not None
