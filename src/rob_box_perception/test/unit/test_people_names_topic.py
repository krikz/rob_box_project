"""Тема имён лиц ``/perception/people/names`` (доска 18.12.2026 01:58Z): ядро сверяет имена до плана, как точки."""

import json

import pytest

from rob_box_perception import people_names_topic as pn


def _row(name=None, epithet=None, person_id="aaaa1111"):
    return {"person_id": person_id, "name": name, "epithet": epithet, "last_encounter_ts": 1.0}


@pytest.mark.unit
def test_names_are_names_then_epithets_like_the_tools_match():
    people = [
        _row("Пётр Сергеевич", "Седой усач"),
        _row("Маша", "Рыжая"),
        _row("Маша", "Кудрявая", person_id="bbbb2222"),
        _row(None, "Человек в очках", person_id="cccc3333"),
        _row(None, None, person_id="dddd4444"),
        _row("Шифу", "Шифу", person_id="eeee5555"),
    ]
    assert pn.names(people) == [
        {"name": "Маша", "aliases": ["Кудрявая", "Рыжая"]},
        {"name": "Пётр Сергеевич", "aliases": ["Седой усач"]},
        {"name": "Человек в очках", "aliases": []},
        {"name": "Шифу", "aliases": []},
    ]


@pytest.mark.unit
def test_payload_matches_the_contract():
    data = json.loads(pn.payload([{"name": "Пётр Сергеевич", "aliases": []}], 1797550000.12345))
    assert data == {"version": 1, "stamp": 1797550000.123, "people": [{"name": "Пётр Сергеевич", "aliases": []}]}
    assert pn.TOPIC == "/perception/people/names"


@pytest.mark.unit
def test_reader_gets_names_and_epithets_in_one_list():
    """Слою карты нужно только «так уже кого-то зовут» (#4369)."""
    people = [_row("Маша", "Рыжая"), _row("Пётр Сергеевич", None, person_id="bbbb2222")]
    assert pn.parse(pn.payload(pn.names(people), 1.0)) == ("Маша", "Рыжая", "Пётр Сергеевич")
    assert pn.parse(pn.payload([], 1.0)) == ()


@pytest.mark.unit
@pytest.mark.parametrize(
    "text",
    [None, "не json", "[1]", "{}", '{"version": 2, "people": []}', '{"version": 1, "people": [{"name": "Маша"}]}'],
)
def test_foreign_message_names_nobody(text):
    assert pn.parse(text) == ()


class _Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


@pytest.mark.unit
def test_publishes_on_change_and_every_five_seconds():
    sent = []
    gallery = [_row("Маша")]
    clock = _Clock()
    topic = pn.PeopleNamesTopic(sent.append, lambda: list(gallery), clock=clock)
    assert topic.tick() is True, "первое - сразу"
    clock.t += pn.CHECK_EVERY_S
    assert topic.tick() is False, "без изменений и раньше 5 с - молчит"
    gallery.append(_row("Пётр Сергеевич", person_id="bbbb2222"))
    clock.t += pn.CHECK_EVERY_S
    assert topic.tick() is True, "новое имя - сразу"
    assert [p["name"] for p in json.loads(sent[-1])["people"]] == ["Маша", "Пётр Сергеевич"]
    clock.t += pn.PUBLISH_EVERY_S
    assert topic.tick() is True, "повтор раз в 5 с"
    assert len(sent) == 3


@pytest.mark.unit
def test_broken_gallery_is_logged_once_and_not_published():
    sent, logged = [], []

    def broken():
        raise RuntimeError("lock timeout")

    topic = pn.PeopleNamesTopic(sent.append, broken, log=logged.append)
    assert topic.tick() is False and topic.tick() is False
    assert sent == [] and len(logged) == 1
