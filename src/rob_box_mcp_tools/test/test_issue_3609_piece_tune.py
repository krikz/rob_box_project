"""#3609: «сыграй X» — играет то, что просили: рингтоны с названием заказа судят партитуры, похожие только словами.

Замер на роботе 24.12: «сыграй имперский марш» → «IMPERIAL GUARDS MARCH» (модель выбирала из двух чужих маршей). Проба
248 заказов нашла и другое: «Moonlight Shadow» вместо сонаты, «Titanic — Nearer My God to Thee» вместо песни из
фильма. Названия ниже — строки каталогов как есть, мелодии свои.
"""

from __future__ import annotations

from dataclasses import replace
from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.engine.classic import ClassicPick
from rob_box_mcp_tools.engine.piece import PieceChain
from rob_box_mcp_tools.engine.piece_tune import STRANGER_MATCH_MIN, piece_tune
from rob_box_mcp_tools.engine.same_piece import one_author, title_gap
from rob_box_mcp_tools.engine.search import PartQuery, Term, ThemeHits, ThemeQuery, short_words
from rob_box_music import knowledge as kn
from rob_box_music.choice import Choice, DeterministicChooser
from rob_box_music.lyrics import sung_language
from rob_box_music.model import PitchEvent
from rob_box_music.works import RTTTL, SCORE, WorkCandidate, WorkRef, WorkWord

from .test_piece_fail_open import Scores, _material, _records

pytestmark = pytest.mark.unit

NAMES = ("c", "c#", "d", "d#", "e", "f", "f#", "g", "g#", "a", "a#", "b")
#: Мелодия заказа, она же с тремя чужими нотами (годность 0,75–0,85) и две совсем другие.
TUNE = (60, 62, 64, 65, 67, 69, 67, 65, 64, 62, 60, 67)
ROUGH = (60, 62, 64, 65, 67, 69, 67, 65, 64, 70, 61, 72)
OTHER = (72, 60, 71, 61, 70, 62, 69, 63, 68, 64, 67, 65)
THIRD = (60, 60, 67, 60, 60, 67, 72, 72, 67, 72, 72, 67)


def _ringtone(notes):
    return "ref:d=4,o=5,b=120:" + ",".join(f"{NAMES[midi % 12]}{midi // 12 - 1}" for midi in notes)


def _score(mid, title, composer, notes):
    line = tuple(PitchEvent(midi, float(n), 1.0, 2) for n, midi in enumerate((notes * 3)[:32]))
    return replace(_material(mid), title=title, composer=composer, melody=line)


def _title_match(ref, title):
    return ref.title_match(title, sum(word.named_in(title) for word in ref.title))


class Shelf(Scores):
    """Индекс партитур: отдаёт те, где стоит хоть одно слово названия, и помнит, чьи ноты читали с диска."""

    def __init__(self, scores):
        super().__init__({f"pdmx:{n}": _score(f"pdmx:{n}", *row) for n, row in enumerate(scores)})
        self.read = []

    def work_candidates(self, ref, limit=8, hooks=(), sung=False):
        rows = [WorkCandidate(mid, SCORE, m.title, m.composer, _title_match(ref, m.title), 0.0, 1.0)
                for mid, m in self.materials.items() if any(word.named_in(m.title) for word in ref.title)
                and (sung_language(m) or not sung)]
        return sorted(rows, key=lambda c: -c.title_match)[:limit]

    def load(self, ids):
        self.read += ids
        return super().load(ids)


class Model:
    """Модель за ``Chooser``: помнит, из чего выбирала; берёт последний вариант или молчит (``silent``)."""

    def __init__(self, silent=False):
        self.asked = []
        self.silent = silent

    def choose(self, question, *, deadline_ms):
        self.asked.append(question.ids())
        if self.silent:
            raise TimeoutError
        return Choice(question.ids()[-1], 0.9, "llm")


def _query(work, words):
    """Слова заказа с написанием в архиве — как их отдаёт поиск темы."""
    return ThemeQuery(work, (PartQuery(work, tuple(Term(word, (alt,)) for word, alt in words.items())),))


def _play(work, words, scores=(), ringtones=(), silent=False):
    """Заказ через настоящую цепочку: ``words`` — слово заказа и его написание в архиве, ``scores`` и ``ringtones`` —
    (название, автор, мелодия). Ответ — что играет, из чего выбирала модель и ``played``."""
    model, shelf = Model(silent), Shelf(scores)
    table = {f"ring{n}": (title, _ringtone(notes), artist) for n, (title, artist, notes) in enumerate(ringtones)}
    dj = SimpleNamespace(work_hits=lambda _work: ThemeHits(tuple(table), query=_query(work, words)), _scores=shelf)
    chain = PieceChain(dj, _records(table), lambda _word: ThemeHits(), lambda q, **_kw: ClassicPick(q, False, ""),
                       chooser=DeterministicChooser(model))
    pick, played, _reasons, _count = chain.play(work, "", 5, None)
    return SimpleNamespace(id=pick.melody_id, asked=model.asked, played=played, read=shelf.read)


MARCH = {"имперский": "imperial", "марш": "march"}
IMPERIAL_MARCH = ("Star Wars - Imperial March 1", "Films And Tv", TUNE)
STRANGE_MARCHES = (("The Imperial Quick Step March", "C.S. Grafulla", OTHER),
                   ("IMPERIAL GUARDS MARCH", "Unknown", THIRD))


def test_strange_marches_never_reach_the_model_and_the_ringtone_plays():
    """Мелодии марша нет ни в одной партитуре: спрашивать модель не о чем, играет рингтон, счёт отказов честный."""
    got = _play("имперский марш", MARCH, STRANGE_MARCHES, [IMPERIAL_MARCH])
    assert (got.id, got.asked) == ("ring0", [])
    assert got.played["scores_failed"] == 2 and got.played["source"] == RTTTL


def test_the_score_with_the_tune_of_the_order_wins_over_a_closer_name():
    got = _play("имперский марш", MARCH, [*STRANGE_MARCHES, ("Star Wars Imperial March for Brass", "", TUNE)],
                [IMPERIAL_MARCH])
    assert (got.id, got.asked) == ("pdmx:2", [])


def test_exact_name_and_the_tune_of_the_ringtone_with_that_name_need_no_model():
    """«Sweet Dreams»: из двух одноимённых партитур мелодию подтвердила вторая, третья — с лишним словом."""
    got = _play("sweet dreams", {"sweet": "sweet", "dreams": "dreams"},
                [("Sweet Dreams", "James Clinton", ROUGH), ("Sweet Dreams", "Frank Maronas", TUNE),
                 ("Sweet Dreams for Bb Clarinet", "Eurythmics", TUNE)], [("Sweet Dreams", "Eurythmics", TUNE)])
    assert (got.id, got.asked) == ("pdmx:1", [])


def test_a_ringtone_with_extra_words_does_not_judge_the_score_with_the_exact_name():
    """«Believer»: в архиве только «I'm A Believer» — другая песня; партитура с точным названием остаётся."""
    got = _play("believer", {"believer": "believer"}, [("Believer", "Imagine Dragons", OTHER)],
                [("I'm A Believer", "Smash Mouth", TUNE)])
    assert (got.id, got.played["source"]) == ("pdmx:0", SCORE)


def test_one_tune_under_the_exact_name_leaves_other_names_out():
    """Три «Yesterday» — одна песня: «So Yesterday» ей не соперник."""
    yesterday = [("Yesterday", "Beatles", TUNE), ("Yesterday V2.0", "Beatles", TUNE), ("So Yesterday", "Hilary", OTHER)]
    assert _play("yesterday", {"yesterday": "yesterday"}, ringtones=yesterday).asked == []


def test_different_songs_of_one_name_are_for_the_model():
    breathe = [("Breathe", "Prodigy", TUNE), ("Breathe", "Pink Floyd", OTHER), ("Breathe", "Midge Ure", THIRD)]
    got = _play("breathe", {"breathe": "breathe"}, ringtones=breathe)
    assert (got.id, got.asked) == ("ring2", [("ring0", "ring1", "ring2")])


def test_without_an_answer_the_closest_name_plays():
    """Модель молчит: играет «Titanic», а не первая по очкам «Titanic — Nearer My God to Thee»."""
    titanic = [("Titanic - Nearer My God to Thee", "Lowell Mason", OTHER), ("Titanic", "James Horner", TUNE)]
    got = _play("титаник", {"титаник": "titanic"}, titanic, silent=True)
    assert (got.id, len(got.asked)) == ("pdmx:1", 1)


def test_versions_of_one_piece_play_without_reading_notes_of_all():
    """Версии одной пьесы видны по названиям и автору: с диска читаются ноты только той, что играет."""
    elise = [("Für Elise", "Ludwig van Beethoven", TUNE), ("Fur Elise THIS ONE!", "Beethoven", TUNE)]
    got = _play("элизе", {"элизе": "elise"}, elise)
    assert (got.id, got.asked, set(got.read)) == ("pdmx:0", [], {"pdmx:0"})


def test_a_short_word_of_the_order_is_a_word_of_the_title():
    """«Аве мария» — «Ave Maria», а не «Maria»: слова короче четырёх букв поиск архива отбрасывает."""
    assert short_words("сыграй аве мария") == ("аве",)
    got = _play("аве мария", {"мария": "maria"}, [("Maria", "Ricky Martin", OTHER), ("Ave Maria", "Schubert", TUNE)])
    assert (got.id, got.asked) == ("pdmx:1", [])


def test_a_short_word_no_score_knows_stays_out():
    got = _play("эта мария", {"мария": "maria"}, [("Maria", "Ricky Martin", OTHER)])
    assert (got.id, got.played["replacement_for"]) == ("pdmx:0", None)


def _ref(*title, composer=()):
    return WorkRef(tuple(WorkWord((s,)) for s in composer), tuple(WorkWord((s,)) for s in title))


def _candidate(cid, kind, title, composer="", match=kn.TITLE_EXACT):
    return WorkCandidate(cid, kind, title, composer, match)


@pytest.mark.parametrize("ref, title, composer, gap", [
    (_ref("believer"), "Believer", "Imagine Dragons", (0, 0)),
    (_ref("believer"), "I'm A Believer", "Smash Mouth", (2, 0)),
    (_ref("clair", "lune"), "Clair de Lune", "Debussy", (0, 0)),  # служебное слово чужого языка
    (_ref("kalinka"), "Калинка", "", (0, 0)),  # то же слово кириллицей
    (_ref("kalinka"), "Kalinka V2.0", "", (0, 0)),  # версия записи — не слово
    (_ref("fur", "elise"), "Für Elise (Easy)", "Beethoven", (0, 0)),  # диакритика; скобки — не название
    (_ref("elise"), "Beethoven - Elise", "L. v. Beethoven", (0, 0)),  # имя автора — не название
    (_ref("poljot", "valkyries"), "Ride Of The Valkyries", "Wagner", (0, 1)),  # слово на двух языках
    (_ref("poljot", "valkyries"), "Valkyries", "Wagner", (1, 1)),
])
def test_how_far_a_title_is_from_the_order(ref, title, composer, gap):
    assert title_gap(ref, _candidate("x", SCORE, title, composer)) == gap


def test_one_author_is_a_common_word_of_the_composer_fields():
    ref = _ref("king")
    grieg = [_candidate("a", SCORE, "Mountain King", "Edvard Grieg"),
             _candidate("b", SCORE, "Mountain King", "Edvard GriegArr. D. Wattis"),
             _candidate("c", RTTTL, "E. Grieg - Mountain King")]
    assert one_author(ref, grieg)
    assert not one_author(ref, [grieg[0], _candidate("d", SCORE, "Mountain King", "Savatage")])


def _judge(ref, ringtones, scores, match=kn.TITLE_EXACT):
    """Приговор партитурам: ``ringtones`` и ``scores`` — (название, автор, мелодия); ``match`` — как поиск оценил
    названия рингтонов."""
    sounds = [_candidate(f"ring{n}", RTTTL, title, artist, match)
              for n, (title, artist, _notes) in enumerate(ringtones)]
    papers = [_candidate(f"pdmx:{n}", SCORE, title, composer, _title_match(ref, title))
              for n, (title, composer, _notes) in enumerate(scores)]
    records = {f"ring{n}": ({"rtttl": notes if isinstance(notes, str) else _ringtone(notes)}, title)
               for n, (title, _artist, notes) in enumerate(ringtones)}
    notes = {f"pdmx:{n}": _score(f"pdmx:{n}", *row) for n, row in enumerate(scores) if row[2]}
    tune = piece_tune(ref, [*papers, *sounds], records, notes)
    return tune, papers


def test_a_stranger_needs_almost_the_whole_tune():
    """Лишние слова и чужой автор — почти вся мелодия; точное название или общий автор — обычная доля эталона."""
    tune, papers = _judge(_ref("imagine"), [("Imagine", "John Lennon", TUNE)],
                          [("Imagine", "Yoko", ROUGH), ("Imagine for Choir", "J. Lennon", ROUGH),
                           ("Imagine That Day", "Somebody", ROUGH), ("Imagine That Day", "Somebody", TUNE)])
    assert [tune.bar(c) for c in papers] == [kn.CLASSIC_REF_MATCH_MIN] * 2 + [STRANGER_MATCH_MIN] * 2
    assert kn.CLASSIC_REF_MATCH_MIN <= tune.heard(papers[0]) < STRANGER_MATCH_MIN
    assert [tune.mute(c) for c in papers] == [False, False, True, False]


def test_an_empty_ringtone_judges_nobody():
    """В архиве есть записи без нот («Menuet», «Swan Lake»): судья — «Swan Lake Ballet», у неё ноты есть."""
    tune, papers = _judge(_ref("swan", "lake"), [("Swan Lake", "", "swan:d=32,o=5,b=300:")], [("Swan Lake", "", OTHER)])
    assert tune.refs == () and not tune.mute(papers[0]) and tune.references(papers[0]) == ()
    tune, papers = _judge(_ref("swan", "lake"),
                          [("Swan Lake", "", "swan:d=32,o=5,b=300:"), ("Swan Lake Ballet", "", TUNE)],
                          [("Swan Lake", "", TUNE), ("Swan Lake", "", OTHER)])
    assert [tune.mute(c) for c in papers] == [False, False] and tune.references(papers[0]) == (_ringtone(TUNE),)


def test_a_piece_with_a_named_author_is_not_judged_by_his_other_pieces():
    """«Лунная соната Бетховена»: рингтоны по слову «Бетховен» — «Ode To Joy», её мелодией сонату не судят."""
    ref = _ref("moonlight", "sonata", composer=("beethoven",))
    tune, papers = _judge(ref, [("Ode To Joy", "Beethoven", TUNE)], [("Moonlight Sonata", "Beethoven", OTHER)])
    assert tune.refs == () and not tune.mute(papers[0])


def test_a_ringtone_found_without_words_of_the_order_judges_a_part_of_the_name():
    """Слов заказа в рингтоне нет — поиск нашёл его иначе («танец маленьких утят» — «Chicken Dance»)."""
    tune, papers = _judge(_ref("tanets", "utjat"), [("Chicken Dance", "", TUNE)],
                          [("Tanets", "", OTHER), ("Tanets", "", TUNE), ("Tanets Utjat", "", OTHER)],
                          match=kn.TITLE_PARTIAL)
    assert tune.refs == (_ringtone(TUNE),)
    assert [tune.mute(c) for c in papers] == [True, False, False]


def test_a_score_without_notes_is_mute():
    tune, papers = _judge(_ref("imagine"), [("Imagine", "John Lennon", TUNE)], [("Imagine", "John Lennon", ())])
    assert tune.heard(papers[0]) == 0.0 and tune.mute(papers[0])
