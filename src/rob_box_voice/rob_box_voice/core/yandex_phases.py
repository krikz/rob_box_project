"""Порядок проходов Yandex STT по готовой фразе (#6702).

``stt_node`` отдаёт Yandex записанную фразу целиком, до двух проходов: второй — только если первый вернул пусто
(#1477). ``REAL_TIME`` (+ ``speech_analysis``) разбирает поток как живой: ответ приходит через ~0,28 с на секунду
звука, зато с partial и ``speaker_tag`` (с ADR-0131 — только диагностика). ``FULL_DATA`` разбирает фразу одним
проходом за 0,4–0,8 с на любой длине.

Замер 24.12.2026 на Sound Pi, 180 записей (люди и команды, в тишине и в шуме), каждая в оба прохода: ошибок по
словам 12,8 % у ``FULL_DATA`` и 13,0 % у ``REAL_TIME``, ответ за 0,45 и 2,25 с (медиана). Поэтому на роботе первым
идёт ``FULL_DATA`` (параметр узла ``yandex_phase_order``, ``docker/sound/config/voice_assistant/stt_node.yaml``).
Запасной порядок, когда параметра нет или в нём опечатка, — прежний: ``REAL_TIME``, затем ``FULL_DATA``.

Второй проход фразе с микрофона нужен только в разговоре (:func:`second_pass_only_in_talk`). Журнал робота
24–27.12.2026, 3,2 суток: 726 вторых проходов, текст у 79 — чужая речь, песни, обрывки. К роботу относился один:
«погоду», хвост просьбы через 26 с после зова. Девять из десяти пришлись на тишину. Каждый проход — отдельный
вызов облака, и английский проход пароля (``password_stt``) ждал его конца около двух секунд.

Без ROS: чистые функции, проверяются юнит-тестами.
"""

from __future__ import annotations

import contextlib
from typing import Any, Callable, Iterator, Optional, Sequence

REAL_TIME = "REAL_TIME"
FULL_DATA = "FULL_DATA"
#: Известные проходы (имена ``RecognitionModelOptions.AudioProcessingType`` Yandex v3).
PHASES = (REAL_TIME, FULL_DATA)
#: Порядок до #6702 — и запасной: первым ``REAL_TIME``.
DEFAULT_ORDER = (REAL_TIME, FULL_DATA)
#: Сколько разговор ещё идёт после слов робота или зова, секунд: короткое «да» или «нет» человек говорит сразу.
TALK_S = 30.0


def parse_order(value: Any) -> tuple:
    """Порядок проходов из параметра: известные имена (регистр не важен), без повторов, не пусто.

    Что-то не так (неизвестное имя, повтор, пусто, не список) — порядок по умолчанию: опечатка в YAML не должна
    оставить робота без распознавания.
    """
    if isinstance(value, str) or not isinstance(value, (list, tuple)):
        return DEFAULT_ORDER
    order = tuple(str(item).strip().upper() for item in value)
    if not order or len(set(order)) != len(order) or any(phase not in PHASES for phase in order):
        return DEFAULT_ORDER
    return order


def first_text(
    order: Sequence[str],
    run_phase: Callable[[str], Optional[str]],
    on_next: Optional[Callable[[str, str], None]] = None,
) -> tuple:
    """Проходы по порядку до первого непустого текста: ``(текст, проход)`` или ``(None, None)``.

    ``on_next(прошлый, следующий)`` зовётся перед каждым следующим проходом — строка в журнал, почему он понадобился.
    """
    for index, phase in enumerate(order):
        if index and on_next is not None:
            on_next(order[index - 1], phase)
        text = run_phase(phase)
        if text:
            return text, phase
    return None, None


@contextlib.contextmanager
def second_pass_only_in_talk(node: Any) -> Iterator[None]:
    """На одну фразу с микрофона: разговора с роботом нет — один проход вместо двух.

    Разговор идёт, пока робот говорит, :data:`TALK_S` секунд после его слов или зова и в окне ответа (``EchoWindow``,
    #4509). Первым стоит ``REAL_TIME`` — оба прохода остаются: пусто у него бывает и на речь (#1477).
    """
    whole = node.yandex_phase_order
    echo = getattr(node, "_echo", None)
    if whole[0] == FULL_DATA and echo is not None and echo.quiet_s() > TALK_S and not echo.reply_open():
        node.yandex_phase_order = whole[:1]
    try:
        yield
    finally:
        node.yandex_phase_order = whole
