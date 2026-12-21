"""Порядок проходов Yandex STT по готовой фразе (#6702).

``stt_node`` отдаёт Yandex записанную фразу целиком, до двух проходов: второй — только если первый вернул пусто
(#1477). ``REAL_TIME`` (+ ``speech_analysis``) разбирает поток как живой: ответ приходит через ~0,28 с на секунду
звука, зато с partial для раннего перебивания и ``speaker_tag`` (с ADR-0131 — только диагностика). ``FULL_DATA``
разбирает фразу одним проходом за 0,2–0,6 с на любой длине (Loki робота 17–21.12, на шуме). Порядок задаёт параметр
узла ``yandex_phase_order``; по умолчанию — прежний: ``REAL_TIME``, затем ``FULL_DATA``.

Без ROS: чистые функции, проверяются юнит-тестами.
"""

from __future__ import annotations

from typing import Any, Callable, Optional, Sequence

REAL_TIME = "REAL_TIME"
FULL_DATA = "FULL_DATA"
#: Известные проходы (имена ``RecognitionModelOptions.AudioProcessingType`` Yandex v3).
PHASES = (REAL_TIME, FULL_DATA)
#: Порядок до #6702 — и по умолчанию: первым ``REAL_TIME``.
DEFAULT_ORDER = (REAL_TIME, FULL_DATA)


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
