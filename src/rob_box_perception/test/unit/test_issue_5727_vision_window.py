"""Окно детекций в сообщении контекста: первое и свежее событие объекта, проекция Личности та же (issue #5727).

Робот, 14.12.2026 08:55-08:58Z: ``/perception/context_update`` - 160 КБ дважды в секунду каждому из двух
подписчиков (``mcp_server`` и ``dialog_node``). 161 267 байт из них - ``vision_events_json``: 367 событий за
60 с при одном человеке в кадре (240 силуэтов, 120 детекций лица одного трека, 7 раз чемодан).

Потребитель окна - ``rob_box_mcp_tools.perception_projection._project_vision_events``. Тесты сверяют: по
прореженному списку он строит ровно то же, что по полному окну.
"""

from __future__ import annotations

import importlib.util
import json
import random
from pathlib import Path

import pytest

from rob_box_perception.vision_window import first_and_freshest_per_object, identity

_SRC = Path(__file__).resolve().parents[3]
CAMERA = 'camera_color_optical_frame'
#: Конец окна: stamp сообщения контекста, от него проекция считает возраст детекций.
NOW = 1797238700.0


def _projection():
    """Проекция потребителя, загруженная из файла соседнего пакета: тест не зависит от PYTHONPATH."""
    path = _SRC / 'rob_box_mcp_tools' / 'rob_box_mcp_tools' / 'perception_projection.py'
    spec = importlib.util.spec_from_file_location('perception_projection_5727', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


PROJECTION = _projection()


def _event(ago_s, kind='person', class_name=None, class_id=0, name='', embedding='', track=None,
           cx=0.5, cy=0.5, side=0.3, distance=1.0):
    """Событие в том виде, в каком его кладёт в окно ``on_hailo_vision_event``; ``ago_s`` - секунд до NOW."""
    at = NOW - ago_s
    sec = int(at)
    return {
        'stamp': {'sec': sec, 'nanosec': int(round((at - sec) * 1e9))},
        'source_camera': CAMERA, 'event_type': kind, 'class_name': class_name or kind, 'class_id': class_id,
        'confidence': 0.9, 'bbox_cx': cx, 'bbox_cy': cy, 'bbox_w': side, 'bbox_h': side,
        'distance_m': distance, 'embedding_id': embedding, 'display_name': name,
        'attributes_json': json.dumps({'track_id': track}) if track is not None else '',
    }


def _by_arrival(events):
    """Окно в порядке прихода: события идут по своим stamp (у вида событий один издатель)."""
    return sorted(events, key=lambda item: (item['stamp']['sec'], item['stamp']['nanosec']))


def _project(events):
    return PROJECTION._project_vision_events(json.dumps(events, ensure_ascii=False), NOW)


def _seen(events):
    """Проекция коротко - для сообщения об ошибке: (имя или вид, возраст, дистанция)."""
    return [(entry['name'] or entry['kind'], entry['age_s'], entry['distance_m']) for entry in _project(events)]


def _robot_minute():
    """Окно с робота 14.12: один человек, 60 с - 240 силуэтов, 120 детекций лица одного трека, 7 раз чемодан."""
    people = [_event(60 - n * 0.25, distance=1.2) for n in range(240)]
    faces = [_event(60 - n * 0.5 - 0.1, kind='face', name='Ада', embedding='e-ada', track=2367, cx=0.9, cy=0.87,
                    distance=0.86) for n in range(120)]
    things = [_event(55 - n * 7, kind='object', class_name='suitcase', class_id=28, distance=2.0) for n in range(7)]
    return _by_arrival(people + faces + things)


def test_minute_with_one_person_shrinks_from_161_kb_to_six_events():
    window = _robot_minute()
    thinned = first_and_freshest_per_object(window)
    assert len(window) == 367 and len(thinned) == 6
    assert len(json.dumps(window, ensure_ascii=False)) > 100_000
    assert len(json.dumps(thinned, ensure_ascii=False)) < 3_000
    assert _project(thinned) == _project(window)
    assert [entry['label'] for entry in _project(thinned)] == ['person', 'Ада', 'suitcase']


def _track_recognized_then_not():
    """#4388: один трек то узнан, то нет - одно лицо с именем, а не «незнакомое лицо» рядом с именованным."""
    named = [_event(10 - n * 0.5, kind='face', name='Ада', embedding='e-ada', track=7) for n in range(10)]
    unnamed = [_event(4.9 - n * 0.5, kind='face', track=7) for n in range(10)]
    return named + unnamed


def _track_not_recognized_then_recognized():
    unnamed = [_event(10 - n * 0.5, kind='face', track=7) for n in range(10)]
    named = [_event(4.9 - n * 0.5, kind='face', name='Ада', embedding='e-ada', track=7) for n in range(10)]
    return unnamed + named


def _two_people_in_the_same_frames():
    frames = []
    for n in range(12):
        ago = 6 - n * 0.5
        frames.append(_event(ago, kind='face', name='Ада', embedding='e-ada', track=7, cx=0.3))
        frames.append(_event(ago, kind='face', name='Борис', embedding='e-boris', track=8, cx=0.7))
        frames.append(_event(ago))
    return frames


def _new_track_replaces_the_old_one():
    old = [_event(30 - n * 0.5, kind='face', name='Ада', embedding='e-ada', track=7) for n in range(20)]
    new = [_event(8 - n * 0.5, kind='face', name='Борис', embedding='e-boris', track=9) for n in range(16)]
    return old + new


def _unnamed_face_on_the_place_of_a_named_one():
    """Лица без трека: безымянное на месте именованного из другого кадра - то же лицо (#4388)."""
    named = [_event(5 - n, kind='face', name='Ада', embedding='e-ada', cx=0.5, cy=0.5, distance=1.1)
             for n in range(4)]
    unnamed = [_event(4.6 - n, kind='face', cx=0.52, cy=0.5, distance=1.1) for n in range(4)]
    return named + unnamed


def _everyone_left_forty_seconds_ago():
    faces = [_event(55 - n * 0.5, kind='face', name='Ада', embedding='e-ada', track=7) for n in range(20)]
    people = [_event(55 - n * 0.25) for n in range(60)]
    things = [_event(50 - n * 5, kind='object', class_name=name, class_id=class_id)
              for n, (name, class_id) in enumerate((('chair', 56), ('suitcase', 28), ('chair', 56)))]
    return faces + people + things


def _name_changes_inside_one_track():
    first = [_event(9 - n * 0.5, kind='face', name='Ада', embedding='e-ada', track=7) for n in range(6)]
    second = [_event(5.9 - n * 0.5, kind='face', name='Борис', embedding='e-boris', track=7) for n in range(6)]
    tail = [_event(2.8 - n * 0.5, kind='face', track=7) for n in range(5)]
    return first + second + tail


@pytest.mark.parametrize('window', [
    _track_recognized_then_not, _track_not_recognized_then_recognized, _two_people_in_the_same_frames,
    _new_track_replaces_the_old_one, _unnamed_face_on_the_place_of_a_named_one, _everyone_left_forty_seconds_ago,
    _name_changes_inside_one_track,
], ids=lambda build: build.__name__.strip('_'))
def test_projection_of_the_thinned_window_equals_projection_of_the_whole_window(window):
    events = _by_arrival(window())
    thinned = first_and_freshest_per_object(events)
    assert len(thinned) < len(events)
    assert _project(thinned) == _project(events)


def test_named_and_unnamed_frames_of_one_track_both_stay():
    """Потому «кто это» дробнее ключа проекции: свежий кадр без имени берёт имя у последнего кадра с именем."""
    events = _by_arrival(_track_recognized_then_not())
    thinned = first_and_freshest_per_object(events)
    assert [item['display_name'] for item in thinned] == ['Ада', 'Ада', '', '']
    assert [item['stamp'] for item in thinned] == [events[index]['stamp'] for index in (0, 9, 10, 19)]
    [face] = _project(thinned)
    assert (face['name'], face['age_s']) == ('Ада', 0.4)


def test_first_event_of_an_object_stays_because_the_projection_reads_the_order_of_appearance():
    """Безымянное лицо рядом с двумя именованными проекция относит к тому, кто появился в окне раньше. Ада
    появилась раньше Бориса и замечена ещё раз позже него: с одним свежим событием на объект первым в списке
    оказался бы Борис, и свежая детекция ушла бы ему (так расходились 98 случайных окон из 500)."""
    events = [
        _event(38.8, kind='face', name='Ада', embedding='e-ada', side=0.35, distance=1.1),
        _event(31.7, kind='face', name='Борис', embedding='e-boris', side=0.35, distance=2.4),
        _event(15.5, kind='face', name='Ада', embedding='e-ada', side=0.35, distance=0.8),
        _event(2.2, kind='face', embedding='e-unknown', track=3, cx=0.8, side=0.35, distance=1.1),
    ]
    assert first_and_freshest_per_object(events) == events, 'первое и свежее событие Ады остаются оба'
    only_freshest = events[1:]
    assert _seen(events) == [('Ада', 2.2, 1.1), ('Борис', 31.7, 2.4)]
    assert _seen(only_freshest) == [('Борис', 2.2, 1.1), ('Ада', 15.5, 0.8)], 'без первого события - другой человек'


def _random_window(rng):
    """Случайное окно: треки лиц (узнанных, неузнанных, сменивших имя), лица без трека, силуэты, вещи."""
    who = [('Ада', 'e-ada'), ('Борис', 'e-boris'), ('', ''), ('', 'e-unknown')]
    events = []
    for _ in range(rng.randint(1, 120)):
        ago = round(rng.uniform(0.0, 59.9), rng.choice((1, 2)))
        roll = rng.random()
        if roll < 0.55:
            name, embedding = rng.choice(who)
            events.append(_event(ago, kind='face', name=name, embedding=embedding,
                                 track=rng.choice((None, None, 3, 4, 5)), cx=rng.choice((0.2, 0.5, 0.8)),
                                 cy=rng.choice((0.5, 0.6)), side=rng.choice((0.2, 0.35)),
                                 distance=rng.choice((0.8, 1.1, 2.4, -1.0))))
        elif roll < 0.8:
            events.append(_event(ago, distance=rng.choice((1.0, 3.0))))
        else:
            name, class_id = rng.choice((('chair', 56), ('suitcase', 28), ('cup', 41)))
            events.append(_event(ago, kind='object', class_name=name, class_id=class_id))
    return _by_arrival(events)


def test_projection_is_the_same_on_a_thousand_random_windows():
    rng = random.Random(5727)
    shrunk = 0
    for number in range(1000):
        events = _random_window(rng)
        thinned = first_and_freshest_per_object(events)
        assert _seen(thinned) == _seen(events), f'окно {number}: {len(events)} событий, проекции расходятся'
        assert _project(thinned) == _project(events), f'окно {number}: {len(events)} событий'
        shrunk += len(thinned) < len(events)
    assert shrunk > 800, 'случайные окна должны прореживаться, иначе тест ничего не сверяет'


def test_first_and_freshest_per_identity_in_arrival_order():
    first, second, third, fourth = _event(4), _event(3, kind='face', track=1), _event(2), _event(1)
    assert first_and_freshest_per_object([first, second, third, fourth]) == [first, second, fourth]
    assert first_and_freshest_per_object([first]) == [first]
    assert first_and_freshest_per_object([]) == []


def test_identity_ignores_what_changes_from_frame_to_frame():
    near = _event(5, kind='face', name='Ада', embedding='e-ada', track=7, cx=0.1, distance=0.5)
    far = _event(1, kind='face', name='Ада', embedding='e-ada', track=7, cx=0.9, distance=3.0)
    assert identity(near) == identity(far)
    for other in (dict(far, display_name='Борис'), dict(far, embedding_id='e-boris'),
                  dict(far, attributes_json='{"track_id": 8}'), dict(far, source_camera='rear'),
                  dict(far, event_type='person'), dict(far, class_name='cup'), dict(far, class_id=41)):
        assert identity(other) != identity(far)


def test_garbage_in_attributes_and_missing_stamp_do_not_break_the_window():
    """Мусор в ``attributes_json`` - трека нет; события без ``stamp`` - свежим считается пришедшее позже."""
    broken = dict(_event(2, kind='face'), attributes_json='не json')
    listed = dict(_event(1, kind='face'), attributes_json='[1, 2]')
    assert identity(broken) == identity(listed) == identity(_event(0, kind='face'))
    early, middle, late = ({'event_type': 'person', 'confidence': value} for value in (0.1, 0.2, 0.3))
    assert first_and_freshest_per_object([early, middle, late]) == [early, late]
    odd = [dict(early, stamp='вчера'), dict(middle, stamp={'sec': 'x'}), dict(late, stamp=None)]
    assert first_and_freshest_per_object(odd) == [odd[0], odd[2]]
