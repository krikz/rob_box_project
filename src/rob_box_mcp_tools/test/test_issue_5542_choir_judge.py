"""То ли нашлось для хора (#5542): находку поиска проверяет модель.

Проба 24.12.2026 на роботе, 54 просьбы: «продиджи брэйс» поиск понял как рингтон «Prodigy», «доброе утро, Иван» — как
«Good Morning Blues». Модель здесь подставная: что её спрашивают, чему из ответа верят и что делает просьба, когда
нашлось не то.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.engine import choir_judge as cj
from rob_box_mcp_tools.engine import choir_order as co
from rob_box_mcp_tools.engine.classic import ClassicPick
from rob_box_mcp_tools.engine.engine_tools import SOURCE_DECLINED
from rob_box_mcp_tools.engine.gen import choir as gc
from rob_box_music.request_slots import RequestSlots

from .test_issue_5542_choir_order import LACRIMOSA, RIDE_HEARD, _ask, stand  # noqa: F401 — стенд с хором
from .test_issue_5542_choir_words import Provider, provider  # noqa: F401 — подставная модель

pytestmark = pytest.mark.unit

FOUND = ClassicPick("prodigy", True, title="Продиджи", composer="Out Of Space", work="Prodigy")
BREATHE = {"author": "The Prodigy", "song": "Breathe", "same": False}
RIDE = "ride of the valkyries"
RIGHT, WRONG = cj.Verdict(), cj.Verdict(False)


class Judge:
    """Подставной судья: ответы по порядку; помнит, про что спросили."""

    def __init__(self, *answers):
        self.answers, self.asked = list(answers), []

    def __call__(self, name, pick):
        self.asked.append((name, pick.melody_id))
        return self.answers.pop(0)


@pytest.fixture
def judged(stand):  # noqa: F811 — фикстура
    """Стенд хора, где находку проверяют: ``judged("…", ответы)`` → (итог просьбы, судья)."""
    stand.scores.materials[LACRIMOSA.material_id] = LACRIMOSA

    def ask(text, *answers, **options):
        judge = Judge(*answers)
        stand.req.choir = co.ChoirOrder(stand.maker, stand.req.choir._play, stand.said.append,  # noqa: SLF001
                                        judge=judge, **options)
        return _ask(stand, text), judge

    stand.ask = ask
    return stand


# ── вопрос и ответ ──

def test_the_question_names_the_request_and_the_finding_as_the_catalogue_writes_it():
    asked = cj.question("продиджи брэйс", FOUND)
    assert asked.user == "Просят: «продиджи брэйс». Нашлось: название «Prodigy», исполнитель «Out Of Space»."
    nameless = ClassicPick("вальс", True, title="Вальс")
    assert cj.question("вальс", nameless).user == "Просят: «вальс». Нашлось: название «Вальс»."


@pytest.mark.parametrize("answer, same, wanted", [
    (None, True, ""), ({}, True, ""), ({"author": "x", "song": "y", "same": "нет"}, True, ""),  # не ответила
    (BREATHE, False, "The Prodigy Breathe"),
    ({"author": "Sepultura", "song": "", "same": False}, False, "Sepultura"),
    ({"author": None, "song": None, "same": False}, False, ""),
    # повторила просьбу: этими словами уже искали
    ({"author": "", "song": "Продиджи, Брэйс", "same": False}, False, ""),
])
def test_what_is_taken_from_the_answer(answer, same, wanted):
    assert cj.verdict("продиджи брэйс", FOUND, answer) == cj.Verdict(same, wanted)


@pytest.mark.parametrize("name, title, artist, author, song, same", [
    ("айрон мэн", "Iron Man", "Joel Gonzalez", "", "Iron Man", True),  # исполнителем записан автор переложения
    ("паранойд блэк саббат", "Paranoid", "Black Sabbath", "Black Sabbath", "Paranoid", True),
    ("хэллоу адель", "Hello", "Lionel Richie", "Adele", "Hello", False),  # та же строка, другая песня
    ("доброе утро иван", "Доброе утро", "", "", "Доброе утро", False),  # «Иван» пропал
    ("бумер", "Boomerang Hornpipe", "", "", "Бумер", False),
    ("металлику", "Metallica", "", "Metallica", "", False),
])
def test_a_no_about_the_very_song_the_model_named_is_a_yes(name, title, artist, author, song, same):
    pick = ClassicPick("x", True, title=title, composer=artist, work=title)
    assert cj.verdict(name, pick, {"author": author, "song": song, "same": False}).same is same


def test_the_quick_model_is_asked_and_not_waited_for_long(provider, monkeypatch, caplog):  # noqa: F811
    monkeypatch.setattr(provider, "complete_json", _answers(BREATHE, provider.calls))
    caplog.set_level("INFO")
    judge = cj.harness_judge(env={})
    assert judge("продиджи брэйс", FOUND) == cj.Verdict(False, "The Prodigy Breathe")
    assert provider.calls == [{"think": False, "temperature": 0.0, "model": ""}]
    assert "«продиджи брэйс» — «Продиджи» Out Of Space: не то" in caplog.text


def _answers(answer, calls):
    async def complete_json(system, user, schema, **options):
        calls.append(options)
        return answer

    return complete_json


def test_a_silent_model_does_not_hold_the_song(provider, monkeypatch):  # noqa: F811
    monkeypatch.setattr(cj, "JUDGE_S", 0.05)
    monkeypatch.setattr(provider, "complete_json", _silent(provider))
    assert cj.harness_judge(env={})("калинку", FOUND) == cj.Verdict()


def _silent(made):
    return lambda system, user, schema, **options: Provider.complete_json(made, system, "молчи", schema, **options)


def test_without_a_key_there_is_no_judge(monkeypatch):
    monkeypatch.setattr(cj, "harness_ask_all", lambda *args, **options: None)
    assert cj.harness_judge(env={}) is None


# ── просьба ──

def test_the_right_song_is_sung(judged):
    result, judge = judged.ask(RIDE_HEARD, RIGHT)
    assert result.success and result.data["pending"] == gc.KIND
    assert judge.asked == [("валькирии", "rideofth")]


def test_instead_of_the_wrong_song_the_robot_looks_for_the_one_the_model_recognised(judged):
    result, judge = judged.ask("спой хором лакримозу", cj.Verdict(False, RIDE), RIGHT)
    assert result.success and result.data["melody_id"] == "rideofth"
    assert judge.asked == [("лакримозу", LACRIMOSA.material_id), ("лакримозу", "rideofth")]


@pytest.mark.parametrize("answers", [
    (WRONG,),                                     # песни модель не узнала
    (cj.Verdict(False, "чего нет в архиве"),),    # узнала, а нашлось опять то же
    (cj.Verdict(False, RIDE), WRONG),             # нашлось опять не то
])
def test_another_song_is_not_sung_instead(judged, answers):
    result, judge = judged.ask("спой хором лакримозу", *answers)
    assert not result.success and result.data["reason"] == SOURCE_DECLINED
    assert result.data["message"] == "Не нашёл ноты «лакримозу»."
    assert not judge.answers and not judged.jobs


@pytest.mark.parametrize("confirmed, source, asked", [
    (True, "code", 0), (False, "code", 1), (True, "llm", 1)])
def test_the_title_the_catalogue_knows_is_not_asked_about(judged, confirmed, source, asked):
    slots = RequestSlots("валькирии", work="Ride of the Valkyries", work_confirmed=confirmed, source=source)
    judged.req._slots = SimpleNamespace(parse=lambda *args, **options: slots)  # noqa: SLF001
    result, judge = judged.ask(RIDE_HEARD, RIGHT)
    assert result.success and len(judge.asked) == asked


def test_new_words_do_not_go_on_the_wrong_tune(judged, monkeypatch):
    monkeypatch.setattr(co, "write_song", lambda ask, said, topic="": None)
    result, judge = judged.ask("спой хором приглашение на новый год под валькирии", WRONG, ask="модель")
    assert result.success and result.data["pending"] == co.NEW_SONG and "melody_id" not in result.data
    assert result.data["source_message"].endswith(" Нот «валькирии» не нашёл — мелодия будет своя.")
    assert judge.asked == [("валькирии", "rideofth")]
