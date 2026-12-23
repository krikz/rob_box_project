"""Пароль-отзыв без вейка (#6706): на «emerge» робот отвечает «Unfold!», на «unfold» — «Emerge!».

Просьба владельца 21.12.2026: игра без вейка, ответ сразу, без модели. STT русский и пишет английские слова кириллицей
как придётся — журнал робота: «анфолт», «эллердж анфол», «эмирович». Поэтому слово сравнивается по звучанию: кириллица
переводится в латинскую транскрипцию (:func:`phonetic`) и сверяется с формами пароля по расстоянию Левенштейна
(:data:`MAX_DISTANCE` от длины), плюс известные искажения STT, далёкие по звучанию (:data:`_KNOWN`).

Слово STT бывает разорвано: «и марч анфолт» — это «emerge, unfold». Поэтому соседние слова фразы ещё и склеиваются,
но склеенное сверяется строже (:data:`GLUED_DISTANCE`), чтобы «и речь» паролем не стало. Если по-русски вышло пусто или
лишь похоже на пароль (:func:`near_password`), ``stt_node`` слушает запись ещё раз по-английски — ``password_stt``.

Срабатывает только фраза-пароль: одно слово, пара слов-паролей («эмёрдж анфолд» — по первому) или пароль после вейка.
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
#: То же для слова, склеенного из соседних слов фразы («и марч» → «имарч»): одна правка из шести букв.
GLUED_DISTANCE = 0.2
#: Порог «похоже, но не пароль» (:func:`near_password`): так далеко STT уводил «emerge» 23.12 («эльрович» — 0,63).
NEAR_DISTANCE = 0.65
#: Длиннее фраза-пароль не бывает, слов: пара, где каждое слово разорвано надвое.
MAX_WORDS = 4
#: Как пароль может звучать: латиница — как пишется, кириллица — транскрипцией :func:`phonetic`
#: («эмердж», «имердж», «эмерж», «эмерч», «имерч» → ``emerdzh``, ``imerdzh``, ``emerzh``, ``emerch``, ``imerch``;
#: «анфолд» → ``anfold``).
_FORMS = {
    EMERGE: ("emerge", "emerdzh", "imerdzh", "emerzh", "emerch", "imerch"),
    UNFOLD: ("unfold", "anfold"),
}
#: Искажения STT, далёкие по звучанию, но услышанные на паролях (журнал робота 21.12 и 23.12.2026).
_KNOWN = {
    "эмирович": EMERGE,
    "элерович": EMERGE,
    "эльрович": EMERGE,
    "леч": EMERGE,
    "и ночь": EMERGE,
    "не ночь": EMERGE,
    "и мне ночь": EMERGE,
    "или орч": EMERGE,
    "анхуолт": UNFOLD,
}
#: Обычные слова, похожие на пароль или которыми STT его пишет, — пароль только рядом с другим («иначе анфолт»).
_KNOWN_IN_PAIR = {"иначе": EMERGE, "имеешь": EMERGE, "и меч": EMERGE}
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


def _nearest(key: str) -> tuple:
    """Ближайшая по звучанию форма пароля: ``(доля правок, пароль)``."""
    return min(
        ((_distance(key, form) / max(len(key), len(form)), word) for word, forms in _FORMS.items() for form in forms),
        key=lambda item: item[0],
    )


def word_of(heard: str) -> Optional[str]:
    """Какой пароль это слово само по себе (``EMERGE``/``UNFOLD``) или ``None``; несколько слов — разорванный STT."""
    spoken = heard.lower().replace("ё", "е")
    if spoken in _KNOWN or spoken in _KNOWN_IN_PAIR:
        return _KNOWN.get(spoken)
    share, word = _nearest(phonetic(heard))
    return word if share <= (GLUED_DISTANCE if " " in heard else MAX_DISTANCE) else None


def near_password(text: str) -> bool:
    """Похоже на пароль, но не он: одно искажённое слово или его обрывки — повод переспросить STT по-английски."""
    tokens = _WORD.findall((text or "").lower())
    if not 1 <= len(tokens) <= MAX_WORDS or password_of(text) is not None:
        return False
    return _nearest(phonetic("".join(tokens)))[0] <= NEAR_DISTANCE


def password_of(text: str, wake_words: Sequence[str] = ()) -> Optional[str]:
    """Пароль фразы: одно слово-пароль, пара слов-паролей (по первому) или пароль после вейка; иначе ``None``."""
    rest = strip_wake_word(text, wake_words) if wake_addresses(text, wake_words) else text
    tokens = _WORD.findall((rest or "").lower())
    if not 1 <= len(tokens) <= MAX_WORDS:
        return None
    pairs = ((" ".join(tokens[:cut]), " ".join(tokens[cut:])) for cut in range(1, len(tokens)))
    return word_of(" ".join(tokens)) or next((word for pair in pairs if (word := _first_of(*pair))), None)


def _first_of(first: str, second: str) -> Optional[str]:
    """Первый пароль пары или ``None``: слово, похожее на обычное, — пароль, только если второе — другой пароль."""
    word, other = word_of(first), word_of(second)
    if word is None and other is not None:
        word = _KNOWN_IN_PAIR.get(first)
    return word if word and other else None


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
