"""Окно детекций в контексте Личности: первое и самое свежее событие каждого объекта (issue #5727).

``context_aggregator_node`` держит ``VisionEvent`` за ``memory_window`` секунд и дважды в секунду
публиковал в ``PerceptionEvent.vision_events_json`` всё окно. Робот, 14.12.2026, один человек в кадре:
367 событий за 60 с, 161 КБ на сообщение, 330 КБ/с каждому из двух подписчиков круглые сутки.

Потребитель окна (``rob_box_mcp_tools.perception_projection``) берёт из него по объекту одну запись:
самую свежую детекцию и имя, встреченное у объекта в окне (issue #4352, #4388). Объект он различает по
треку лица, ``embedding_id``, имени и виду события. Здесь окно прореживается до того, что ему нужно: на
каждое сочетание сырых полей «кто это» (:func:`identity`) остаются два события - первое в окне и самое
свежее.

* Сочетание дробнее ключа потребителя (узнанный и неузнанный кадр одного трека - два сочетания), поэтому
  в списке остаются и самая свежая детекция объекта, и последняя его детекция с именем.
* Первое событие остаётся ради порядка: безымянное лицо рядом с двумя именованными потребитель относит
  к тому, кто появился в окне раньше. Без первых событий порядок появления менялся, и из 500 случайных
  окон 98 давали другую проекцию.

Так проекция по прореженному списку совпадает с проекцией по полному окну (тест
``test_issue_5727_vision_window``). Условие: события одного объекта приходят в порядке своих ``stamp`` -
у каждого вида событий один издатель. Сырой поток по-прежнему в ``/vision/hailo/events``.

Чистый модуль без ROS.
"""

from __future__ import annotations

import json
from typing import Any, Dict, List, Mapping, Sequence, Tuple

#: Сочетание сырых полей события, которое значит «кто это».
Identity = Tuple[str, ...]


def _track_id(event: Mapping[str, Any]) -> str:
    """Трек лица: поле события или ключ ``track_id`` в ``attributes_json`` (поля трека у ``VisionEvent.msg``
    нет, ADR-0130 §2.14). Трека нет или в ``attributes_json`` мусор - пустая строка."""
    raw = event.get('track_id')
    if raw in (None, ''):
        attributes = event.get('attributes_json')
        if not isinstance(attributes, str) or not attributes:
            return ''
        try:
            parsed = json.loads(attributes)
        except ValueError:
            return ''
        raw = parsed.get('track_id') if isinstance(parsed, dict) else None
    return '' if raw in (None, '') else str(raw)


def identity(event: Mapping[str, Any]) -> Identity:
    """«Кто это» по сырым полям: камера, вид события, класс, ``embedding_id``, имя, трек. Рамка, дистанция,
    уверенность и ``stamp`` сюда не входят - они меняются от кадра к кадру у одного и того же объекта."""
    return (
        str(event.get('source_camera') or ''),
        str(event.get('event_type') or ''),
        str(event.get('class_name') or ''),
        str(event.get('class_id')),
        str(event.get('embedding_id') or ''),
        str(event.get('display_name') or ''),
        _track_id(event),
    )


def _stamp(event: Mapping[str, Any]) -> float:
    stamp = event.get('stamp')
    if not isinstance(stamp, Mapping):
        return 0.0
    try:
        return float(stamp.get('sec', 0)) + float(stamp.get('nanosec', 0)) * 1e-9
    except (TypeError, ValueError):
        return 0.0


def first_and_freshest_per_object(events: Sequence[Mapping[str, Any]]) -> List[Mapping[str, Any]]:
    """Первое и самое свежее событие каждого «кто это» (свежее - по ``stamp``, при равных - пришедшее
    позже; у объекта с одним событием это одно и то же событие). Порядок списка - порядок прихода."""
    first: Dict[Identity, int] = {}
    freshest: Dict[Identity, Tuple[float, int]] = {}
    for index, event in enumerate(events):
        key = identity(event)
        first.setdefault(key, index)
        rank = (_stamp(event), index)
        if key not in freshest or rank > freshest[key]:
            freshest[key] = rank
    kept = set(first.values()) | {index for _when, index in freshest.values()}
    return [events[index] for index in sorted(kept)]


__all__ = ['Identity', 'first_and_freshest_per_object', 'identity']
