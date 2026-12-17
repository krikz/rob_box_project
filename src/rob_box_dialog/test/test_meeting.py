"""Unit-тесты :mod:`rob_box_dialog.meeting` — перенесены из v1 ``core/meeting.py`` вместе с модулем (#3912;
issue #2599 сценарий-заказчик, ADR-0102 «Повод», ADR-0123).

Покрывают:

- ``parse_meeting_marker`` — что считается маркером Встречи, а что —
  рядовым мусором из общего топика ``/vision/hailo/events``. Отдельно —
  анти-выдумочное правило (ADR-0089 §2.2, #2583): ``source_camera`` в
  ``{"stub", "unknown"}`` не порождает маркер, даже если JSON валиден.

Приветствие знакомого после долгой разлуки — исключение Шифу 21.10 из В12′
(ADR-0150 §18.3; #3695): одна фраза по имени, без вопросов; незнакомец молчит.
"""

from __future__ import annotations

import time

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.meeting import (
    MeetingGreeter,
    MeetingMarker,
    LookRemark,
    greet_on_meeting,
    load_seen,
    look_remark_ok,
    parse_look_remark,
    parse_meeting_marker,
    remark_on_meeting,
    save_seen,
    time_of_day_greeting,
    unprompted_quiet,
)
from rob_box_dialog.session import Session


# ---------------------------------------------------------------------------
# parse_meeting_marker
# ---------------------------------------------------------------------------


class TestParseMeetingMarker:
    """Разбор маркера Встречи из ``VisionEvent.attributes_json``."""

    def _good_payload(self, **overrides) -> str:
        import json

        payload = {
            'encounter': 'start',
            'person_id': 'p1',
            'name': 'Денис',
            'is_new': False,
            'similarity': 0.87,
            'encounter_count': 3,
            'face_px': 120.0,
            'privacy_mode': 'workshop',
        }
        payload.update(overrides)
        return json.dumps(payload, ensure_ascii=False)

    def test_wrong_event_type_returns_none(self) -> None:
        marker = parse_meeting_marker('person', self._good_payload(), source_camera='main_camera')
        assert marker is None

    def test_empty_attributes_json_returns_none(self) -> None:
        marker = parse_meeting_marker('face', '', source_camera='main_camera')
        assert marker is None

    def test_malformed_json_returns_none(self) -> None:
        marker = parse_meeting_marker('face', '{not valid json', source_camera='main_camera')
        assert marker is None

    def test_non_json_garbage_returns_none(self) -> None:
        marker = parse_meeting_marker('face', 'просто строка', source_camera='main_camera')
        assert marker is None

    def test_json_but_not_a_dict_returns_none(self) -> None:
        marker = parse_meeting_marker('face', '[1, 2, 3]', source_camera='main_camera')
        assert marker is None

    def test_valid_json_without_encounter_start_returns_none(self) -> None:
        marker = parse_meeting_marker(
            'face', self._good_payload(encounter='update'), source_camera='main_camera'
        )
        assert marker is None

    def test_missing_encounter_key_returns_none(self) -> None:
        import json

        payload = {'person_id': 'p1', 'name': 'Денис'}
        marker = parse_meeting_marker('face', json.dumps(payload), source_camera='main_camera')
        assert marker is None

    def test_marker_without_person_id_returns_none(self) -> None:
        marker = parse_meeting_marker('face', self._good_payload(person_id=''), source_camera='main_camera')
        assert marker is None

    def test_missing_person_id_key_returns_none(self) -> None:
        import json

        payload = {'encounter': 'start', 'name': 'Денис'}
        marker = parse_meeting_marker('face', json.dumps(payload), source_camera='main_camera')
        assert marker is None

    def test_good_payload_returns_populated_marker(self) -> None:
        marker = parse_meeting_marker('face', self._good_payload(), source_camera='main_camera')
        assert marker == MeetingMarker(
            person_id='p1',
            name='Денис',
            is_new=False,
            similarity=0.87,
            encounter_count=3,
            face_px=120.0,
            privacy_mode='workshop',
            # Источник кадра переносится в маркер как есть: у OccasionGate
            # свой стаб-фильтр по этому полю (ADR-0089 §2.2, #2583).
            source_camera='main_camera',
        )
        assert marker.is_named is True

    def test_good_payload_unnamed_person(self) -> None:
        marker = parse_meeting_marker('face', self._good_payload(name=''), source_camera='main_camera')
        assert marker is not None
        assert marker.is_named is False

    @pytest.mark.parametrize('bad_camera', ['stub', 'unknown'])
    def test_stub_or_unknown_camera_returns_none(self, bad_camera: str) -> None:
        """Анти-выдумочное правило: робот не здоровается с несуществующими людьми."""
        marker = parse_meeting_marker('face', self._good_payload(), source_camera=bad_camera)
        assert marker is None

    def test_empty_source_camera_is_not_treated_as_stub(self) -> None:
        """Пустая строка значит «источник не передали», а не «выдумано» —
        это НЕ должно отсекаться тем же правилом, что stub/unknown."""
        marker = parse_meeting_marker('face', self._good_payload(), source_camera='')
        assert marker is not None
        assert marker.person_id == 'p1'

    def test_default_source_camera_argument_is_empty_and_allowed(self) -> None:
        """``source_camera`` по умолчанию — пустая строка, не stub."""
        marker = parse_meeting_marker('face', self._good_payload())
        assert marker is not None


HOUR = 3600.0


class _Clock:
    def __init__(self) -> None:
        self.now = 1000.0

    def __call__(self) -> float:
        return self.now


def _one_day(_at: float) -> time.struct_time:
    """Местное время без смены дня: тесты порога 20 ч не зависят от часового пояса машины и часа старта."""
    return time.gmtime(12 * 3600)


def _marker(name: str = 'Денис', person_id: str = 'p1', is_new: bool = False, count: int = 3) -> MeetingMarker:
    return MeetingMarker(person_id=person_id, name=name, is_new=is_new, similarity=0.9,
                         encounter_count=count, face_px=100.0, privacy_mode='workshop')


class _Meet:
    """Обвязка: часы, греттер, список сказанного."""

    def __init__(self, hour: int = 10, idle: bool = True, allowed: bool = True) -> None:
        self.clock = _Clock()
        wall = time.struct_time((2026, 10, 21, hour, 0, 0, 2, 294, 0))
        self.greeter = MeetingGreeter(clock=self.clock, wall_clock=lambda: wall, local_time=_one_day)
        self.said: list = []
        self.idle = idle
        self.allowed = allowed

    def meet(self, marker: MeetingMarker):
        return greet_on_meeting(self.greeter, marker, idle=self.idle,
                                allowed=lambda m: self.allowed, speak=self.said.append)


@pytest.mark.parametrize('hour,expected', [(4, 'Доброй ночи'), (5, 'Доброе утро'), (12, 'Добрый день'),
                                           (18, 'Добрый вечер'), (23, 'Доброй ночи')])
def test_time_of_day(hour: int, expected: str) -> None:
    assert time_of_day_greeting(hour) == expected


class TestGreetAfterLongAbsence:
    def test_known_after_21_hours_gets_one_phrase_with_name(self) -> None:
        m = _Meet()
        m.meet(_marker(count=1))  # первая встреча в запуске: просто запомнили
        assert m.said == []
        m.clock.now += 21 * HOUR
        phrase = m.meet(_marker())
        assert phrase is not None and 'Денис' in phrase
        assert m.said == [phrase]

    def test_phrase_has_time_of_day(self) -> None:
        m = _Meet(hour=19)
        m.meet(_marker(count=1))
        m.clock.now += 21 * HOUR
        m.meet(_marker())
        assert m.said and 'Добрый вечер' in m.said[0]

    def test_again_after_one_hour_is_silent(self) -> None:
        m = _Meet()
        m.meet(_marker(count=1))
        m.clock.now += 21 * HOUR
        m.meet(_marker())
        m.clock.now += HOUR
        assert m.meet(_marker()) is None
        assert len(m.said) == 1

    def test_phrase_is_not_a_question(self) -> None:
        m = _Meet()
        for seed in range(30):
            m.greeter._rng.seed(seed)
            assert '?' not in m.greeter.compose(_marker())

    def test_after_restart_known_person_greeted_once(self) -> None:
        m = _Meet()
        assert m.meet(_marker(count=5)) is not None
        m.clock.now += 60
        assert m.meet(_marker(count=6)) is None

    def test_first_ever_encounter_is_silent(self) -> None:
        m = _Meet()
        assert m.meet(_marker(count=1)) is None

    def test_fake_face_with_name_after_20_hours_greets_once(self) -> None:
        m = _Meet()
        m.meet(_marker(name='Литвин', person_id='fake', count=1))
        m.clock.now += 20 * HOUR
        assert 'Литвин' in m.meet(_marker(name='Литвин', person_id='fake'))
        m.clock.now += 60
        assert m.meet(_marker(name='Литвин', person_id='fake')) is None


class TestNoGreeting:
    def test_stranger_gets_no_phrase_and_no_question(self) -> None:
        m = _Meet()
        assert m.meet(_marker(name='', is_new=True, count=1)) is None
        m.clock.now += 48 * HOUR
        assert m.meet(_marker(name='', is_new=True, count=1)) is None
        assert m.said == []

    def test_unnamed_returning_face_is_silent(self) -> None:
        m = _Meet()
        m.clock.now += 48 * HOUR
        assert m.meet(_marker(name='', count=7)) is None

    def test_dialogue_active_does_not_interrupt_and_retries_later(self) -> None:
        m = _Meet(idle=False)
        assert m.meet(_marker(count=5)) is None
        assert m.said == []
        m.idle = True
        assert m.meet(_marker(count=5)) is not None

    def test_gate_refusal_does_not_burn_the_greeting(self) -> None:
        m = _Meet(allowed=False)
        assert m.meet(_marker(count=5)) is None
        m.allowed = True
        assert m.meet(_marker(count=5)) is not None

    def test_two_people_both_greeted(self) -> None:
        m = _Meet()
        assert 'Денис' in m.meet(_marker(count=5))
        assert 'Ольга' in m.meet(_marker(name='Ольга', person_id='p2', count=5))


class TestThresholdAndQuiet:
    """Порог «давно» — одна константа знания; «нельзя заговорить самому» — по v2-владельцам (ход, сцены сессии)."""

    def test_just_under_20_hours_is_silent_and_20_hours_greets(self) -> None:
        assert kn.MEETING_LONG_ABSENCE_S == 20 * HOUR
        m = _Meet()
        m.meet(_marker(count=1))
        m.clock.now += 20 * HOUR - 1
        assert m.meet(_marker()) is None
        m.clock.now += 20 * HOUR
        assert m.meet(_marker()) is not None

    def test_quiet_while_turn_runs_or_silenced_or_held(self) -> None:
        session = Session("personality", clock=lambda: 0.0)
        assert unprompted_quiet(session.snapshot, turn_busy=False) is False
        assert unprompted_quiet(session.snapshot, turn_busy=True) is True
        for kind, setter in (("Silence", "user"), ("OperatorHold", "operator")):
            session.push_scene(kind, setter, ttl_s=60.0)
            assert unprompted_quiet(session.snapshot, turn_busy=False) is True, kind
            session.pop_scene(kind)
        session.push_scene("DJ", "code")  # музыка/сет в v1 не глушили приветствие — и здесь не глушат
        assert unprompted_quiet(session.snapshot, turn_busy=False) is False


class TestEpithetOnMarker:
    """ADR-0164 этап 6: кличка лица едет в маркере Встречи; приветствие её не говорит (В1)."""

    def test_marker_carries_epithet(self) -> None:
        payload = TestParseMeetingMarker()._good_payload(epithet='Бородач в синем свитере')
        marker = parse_meeting_marker('face', payload, source_camera='main_camera')
        assert marker is not None and marker.epithet == 'Бородач в синем свитере'

    def test_old_marker_without_epithet_parses(self) -> None:
        marker = parse_meeting_marker('face', TestParseMeetingMarker()._good_payload(), source_camera='main_camera')
        assert marker is not None and marker.epithet == ''

    def test_greeting_does_not_say_epithet(self) -> None:
        m = _Meet()
        base = dict(person_id='p1', name='Денис', is_new=False, similarity=0.9, face_px=100.0,
                    privacy_mode='workshop', epithet='Бородач в синем свитере')
        m.meet(MeetingMarker(encounter_count=1, **base))
        m.clock.now += 21 * HOUR
        phrase = m.meet(MeetingMarker(encounter_count=3, **base))
        assert phrase is not None and 'Денис' in phrase
        assert 'Бородач' not in phrase



class TestMemorySurvivesRestart:
    """15.12.2026: «Сколько лет, сколько зим» Денчику после каждого перезапуска ``voice-assistant`` (07:49, 09:24, 12:19,
    13:47 — через 1,5–3 ч). Память «когда видели» — в файле ``seen_file``, новый процесс читает её."""

    WALL = time.struct_time((2026, 12, 15, 10, 0, 0, 1, 349, 0))

    def _process(self, clock: _Clock, path) -> MeetingGreeter:
        return MeetingGreeter(clock=clock, wall_clock=lambda: self.WALL, seen_file=str(path), local_time=_one_day)

    @staticmethod
    def _meet(greeter: MeetingGreeter, marker: MeetingMarker):
        return greet_on_meeting(greeter, marker, idle=True, allowed=lambda met: True, speak=lambda phrase: None)

    def test_restart_after_hour_and_half_is_silent_and_20_hours_greets(self, tmp_path) -> None:
        clock = _Clock()
        path = tmp_path / "meeting_seen.json"
        assert self._meet(self._process(clock, path), _marker(count=440)) is not None  # памяти ещё нет
        clock.now += 1.5 * HOUR
        assert self._meet(self._process(clock, path), _marker(count=441)) is None  # перезапуск: помнит
        clock.now += 20 * HOUR
        assert self._meet(self._process(clock, path), _marker(count=442)) is not None

    def test_silent_sighting_is_remembered_too(self, tmp_path) -> None:
        clock = _Clock()
        path = tmp_path / "meeting_seen.json"
        first = self._process(clock, path)
        assert self._meet(first, _marker(count=5)) is not None
        clock.now += 19 * HOUR
        assert self._meet(first, _marker(count=6)) is None  # видели, молча
        clock.now += 2 * HOUR  # 21 ч от приветствия, 2 ч от встречи молча
        assert self._meet(self._process(clock, path), _marker(count=7)) is None

    def test_file_holds_wall_time_of_each_person(self, tmp_path) -> None:
        clock = _Clock()
        path = tmp_path / "meeting_seen.json"
        greeter = self._process(clock, path)
        self._meet(greeter, _marker(count=5))
        clock.now += 60
        self._meet(greeter, _marker(name='', person_id='stranger', count=1))
        assert load_seen(str(path)) == {'p1': 1000.0, 'stranger': 1060.0}
        assert not (tmp_path / "meeting_seen.json.tmp").exists()

    @pytest.mark.parametrize('content', [None, '', 'не json', '[1, 2]', '{"seen": [1]}',
                                         '{"seen": {"p1": "вчера"}}', '{"seen": {"p1": true}}',
                                         '{"seen": {"p1": -5}}'])
    def test_no_memory_keeps_rule_without_memory(self, tmp_path, content) -> None:
        path = tmp_path / "meeting_seen.json"
        if content is not None:
            path.write_text(content, encoding="utf-8")
        greeter = self._process(_Clock(), path)
        assert self._meet(greeter, _marker(count=1)) is None
        assert self._meet(greeter, _marker(name='Ольга', person_id='p2', count=5)) is not None

    def test_clock_behind_record_means_unknown_absence(self, tmp_path) -> None:
        clock = _Clock()
        path = tmp_path / "meeting_seen.json"
        save_seen(str(path), {'p1': clock.now + HOUR})  # часы платы ушли назад (#5349)
        assert self._meet(self._process(clock, path), _marker(count=5)) is not None

    def test_write_failure_does_not_stop_the_greeting(self, tmp_path) -> None:
        clock = _Clock()
        path = tmp_path / "нет_каталога" / "meeting_seen.json"
        said: list = []
        greeter = self._process(clock, path)
        phrase = greet_on_meeting(greeter, _marker(count=5), idle=True, allowed=lambda met: True, speak=said.append)
        assert phrase is not None and said == [phrase]
        assert save_seen(str(path), {'p1': clock.now}) is False

    def test_file_keeps_most_recent_people(self, tmp_path) -> None:
        path = tmp_path / "meeting_seen.json"
        assert save_seen(str(path), {'old': 10.0, 'mid': 20.0, 'new': 30.0}, keep=2) is True
        assert load_seen(str(path)) == {'new': 30.0, 'mid': 20.0}
        assert kn.MEETING_SEEN_MAX_PEOPLE >= 100

    def test_without_file_restart_forgets_as_before(self) -> None:
        clock = _Clock()
        made = [MeetingGreeter(clock=clock, wall_clock=lambda: self.WALL, local_time=_one_day) for _ in range(2)]
        assert self._meet(made[0], _marker(count=5)) is not None
        clock.now += 60
        assert self._meet(made[1], _marker(count=6)) is not None



class TestPhraseOfOccasion:
    """Слова о разлуке — только когда разлуку знаем: память есть и в ней ``long_absence_sec`` и больше."""

    ABSENCE_WORDS = ('Сколько лет', 'Давно', 'забыл')

    def test_unknown_absence_greets_without_absence_words(self) -> None:
        m = _Meet()
        for seed in range(20):
            m.greeter._rng.seed(seed)
            assert m.greeter.occasion(_marker(count=5)) == 'hello'
            phrase = m.greeter.compose(_marker(count=5), 'hello')
            assert 'Денис' in phrase and not any(word in phrase for word in self.ABSENCE_WORDS), phrase

    def test_known_long_absence_says_so(self) -> None:
        m = _Meet()
        m.meet(_marker(count=1))
        m.clock.now += 21 * HOUR
        assert m.greeter.occasion(_marker()) == 'long_absence'
        phrases_said = set()
        for seed in range(20):
            m.greeter._rng.seed(seed)
            phrases_said.add(m.greeter.compose(_marker(), 'long_absence'))
        assert all(any(word in phrase for word in self.ABSENCE_WORDS) for phrase in phrases_said)

    def test_greet_on_meeting_speaks_the_phrase_of_its_occasion(self) -> None:
        m = _Meet()
        phrase = m.meet(_marker(count=5))  # первая встреча в запуске без памяти
        assert phrase is not None and not any(word in phrase for word in self.ABSENCE_WORDS)

    def test_silent_cases_have_no_occasion(self) -> None:
        m = _Meet()
        assert m.greeter.occasion(_marker(name='', count=9)) == ''
        assert m.greeter.occasion(_marker(count=1)) == ''
        m.meet(_marker(count=5))
        m.clock.now += HOUR
        assert m.greeter.occasion(_marker(count=6)) == ''



class TestNewDay:
    """Первая встреча знакомого в новом дне робота (с ``MEETING_DAY_START_HOUR`` местного) — приветствие без слов о
    разлуке: 16.12 Денчика видели в 20:19Z, 17.12 в 07:33Z — 11 ч, меньше порога 20 ч, но это утро нового дня."""

    @staticmethod
    def _at(day: int, hour: float) -> float:
        return (day * 24 + hour) * HOUR  # местное время теста — UTC (``local_time=time.gmtime``)

    @staticmethod
    def _greeter(clock: _Clock) -> MeetingGreeter:
        morning = time.struct_time((2026, 12, 17, 8, 0, 0, 3, 351, 0))
        return MeetingGreeter(clock=clock, wall_clock=lambda: morning, local_time=time.gmtime)

    def test_evening_then_morning_greets_once_without_absence_words(self) -> None:
        clock = _Clock()
        clock.now = self._at(10, 20.3)
        greeter = self._greeter(clock)
        greeter.note_seen(_marker())
        clock.now = self._at(11, 7.55)
        said: list = []
        phrase = greet_on_meeting(greeter, _marker(), idle=True, allowed=lambda met: True, speak=said.append)
        assert phrase is not None and 'Доброе утро' in phrase and 'Денис' in phrase
        assert not any(word in phrase for word in TestPhraseOfOccasion.ABSENCE_WORDS)
        clock.now = self._at(11, 9.0)
        assert greet_on_meeting(greeter, _marker(), idle=True, allowed=lambda met: True, speak=said.append) is None
        assert said == [phrase]

    @pytest.mark.parametrize('seen,again,occasion', [
        ((10, 23.0), (11, 2.0), ''),  # после полуночи до 05:00 — тот же день робота
        ((10, 23.0), (11, 4.99), ''),
        ((11, 4.5), (11, 5.5), 'hello'),  # граница дня — 05:00
        ((11, 6.0), (11, 22.0), ''),
        ((10, 6.0), (11, 2.5), 'long_absence'),  # 20,5 ч в одном дне робота — разлука
        ((10, 6.0), (11, 6.5), 'long_absence'),  # и разлука, и новый день — слова о разлуке
    ])
    def test_day_boundary_is_five_in_the_morning(self, seen, again, occasion) -> None:
        assert kn.MEETING_DAY_START_HOUR == 5
        clock = _Clock()
        clock.now = self._at(*seen)
        greeter = self._greeter(clock)
        greeter.note_seen(_marker())
        clock.now = self._at(*again)
        assert greeter.occasion(_marker()) == occasion

    def test_new_day_survives_restart_through_the_file(self, tmp_path) -> None:
        clock = _Clock()
        path = str(tmp_path / "meeting_seen.json")
        clock.now = self._at(10, 20.3)
        first = MeetingGreeter(clock=clock, local_time=time.gmtime, seen_file=path)
        first.note_seen(_marker())
        clock.now = self._at(11, 7.55)
        assert MeetingGreeter(clock=clock, local_time=time.gmtime, seen_file=path).occasion(_marker()) == 'hello'



class TestLookRemark:
    """rob_box_project#6101 (Шифу 17.12 10:07Z): «когда что-то поменялось — причёска, очки, усы сбрил» — реплика модели
    зрения продолжением приветствия; про кожу, вес и здоровье робот молчит."""

    @staticmethod
    def _payload(**overrides) -> str:
        import json

        payload = {"encounter": "remark", "person_id": "p1", "name": "Денис", "remark": "Новая стрижка — тебе идёт!"}
        payload.update(overrides)
        return json.dumps(payload, ensure_ascii=False)

    def test_marker_parses(self) -> None:
        remark = parse_look_remark("face", self._payload(), source_camera="oak_d")
        assert remark == LookRemark(person_id="p1", name="Денис", remark="Новая стрижка — тебе идёт!")

    @pytest.mark.parametrize("event_type,camera,overrides", [
        ("person", "oak_d", {}),
        ("face", "stub", {}),
        ("face", "unknown", {}),
        ("face", "oak_d", {"encounter": "start"}),
        ("face", "oak_d", {"person_id": ""}),
        ("face", "oak_d", {"remark": ""}),
        ("face", "oak_d", {"remark": "А" * 91}),
        ("face", "oak_d", {"remark": "Новые очки!\nИ ещё"}),
        ("face", "oak_d", {"remark": "Кажется, прыщ вылез на лбу"}),
    ])
    def test_garbage_stub_and_bad_remarks_are_dropped(self, event_type, camera, overrides) -> None:
        assert parse_look_remark(event_type, self._payload(**overrides), source_camera=camera) is None

    @pytest.mark.parametrize("remark,ok", [
        ("Усы сбрил — молодеешь!", True),
        ("Новая кожаная куртка — стильно!", True),
        ("Худи новое? Классное!", True),
        ("Очки сменил — более строгий вид.", True),
        ("Весёлый свитер!", True),
        ("Ты похудел!", False),
        ("Кожа сияет!", False),
        ("Выглядишь уставшим.", False),
        ("Немного поправился?", False),
        ("Бледноват сегодня.", False),
    ])
    def test_taboo_is_narrow(self, remark, ok) -> None:
        assert look_remark_ok(remark) is ok

    def _greeted(self):
        m = _Meet()
        assert m.meet(_marker(count=5)) is not None  # приветствие прозвучало
        return m

    def _remark(self, m, **kw):
        remark = LookRemark(person_id=kw.get("person_id", "p1"), name="Денис", remark="Новые очки — отлично!")
        return remark_on_meeting(m.greeter, remark, idle=kw.get("idle", True),
                                 allowed=lambda r: kw.get("allowed", True), speak=m.said.append)

    def test_remark_follows_the_greeting_once(self) -> None:
        m = self._greeted()
        m.clock.now += 5.0
        assert self._remark(m) == "Новые очки — отлично!"
        assert m.said[-1] == "Новые очки — отлично!"
        m.clock.now += 1.0
        assert self._remark(m) is None
        assert len(m.said) == 2

    def test_no_greeting_no_remark(self) -> None:
        m = _Meet()
        assert self._remark(m) is None and m.said == []

    def test_late_remark_is_dropped(self) -> None:
        m = self._greeted()
        m.clock.now += kn.LOOK_REMARK_WINDOW_S + 0.1
        assert self._remark(m) is None
        assert len(m.said) == 1

    def test_busy_or_gated_remark_is_lost_not_retried(self) -> None:
        m = self._greeted()
        m.clock.now += 3.0
        assert self._remark(m, idle=False) is None
        assert self._remark(m) is None  # упущена: позже — уже не продолжение приветствия
        assert len(m.said) == 1

    def test_remark_for_someone_else_is_dropped(self) -> None:
        m = self._greeted()
        assert self._remark(m, person_id="p2") is None
