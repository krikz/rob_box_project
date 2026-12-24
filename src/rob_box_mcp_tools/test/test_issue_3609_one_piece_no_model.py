"""#3609: спорят версии одной пьесы — выбирает код, модель не ждём; разные пьесы по-прежнему судит модель.

Живьём 23.12 10:13Z «сыграй в пещере горного короля»: от фразы до звука 7,6 с, из них 2,6 с модель выбирала между
восемью партитурами одной и той же пьесы Грига. Названия и авторы ниже — строки каталогов как есть.
"""

from __future__ import annotations

from dataclasses import replace
from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.engine.classic import ClassicPick
from rob_box_mcp_tools.engine.piece import PieceChain
from rob_box_mcp_tools.engine.same_piece import rivals, same_piece
from rob_box_mcp_tools.engine.search import ThemeHits
from rob_box_music import knowledge as kn
from rob_box_music.choice import Choice, DeterministicChooser, Option
from rob_box_music.works import SCORE, WorkCandidate, WorkRef, WorkWord

from .test_piece_fail_open import Scores, _hits, _material, _records

pytestmark = pytest.mark.unit

FUR_ELISE = (("Fur Elise", "Ludwig van Beethoven(17701827)"), ("Fur Elise", "Ludwig van Beethoven"),
             ("Fur Elise THIS ONE!", "Beethoven"))
MOUNTAIN_KING = (("In the Hall of the Mountain King from 'Peer Gynt'", "Edward Grieg"),
                 ("In The Hall of the Mountain King", "Edvard GriegArr. D. Wattis"),
                 ("E. Grieg - In the hall of the mountain-king", ""))
BREATHE = (("Breathe no more EVANESCENCE", "Evanescence"), ("This is the air I breathe", "Hillsong"),
           ("Breathe on me breath of God - Miss Mary Whitte", "Miss Mary Whitte"))
MARIO = (("Super Mario World - Overworld", "Koji Kondo"), ("Super Mario Galaxy - Gusty Garden", "Koji Kondo"))
SYMPHONIES = (("Beethoven Symphony No. 5 (1st movement)", "Ludwig van Beethoven"),
              ("Beethoven Symphony No. 7 (2nd movement)", "Ludwig van Beethoven"))


def _words(*spellings):
    return tuple(WorkWord((s,)) for s in spellings)


def _candidates(ref, pieces):
    return [WorkCandidate(f"pdmx:{n}", SCORE, title, composer,
                          ref.title_match(title, sum(w.named_in(title) for w in ref.title)))
            for n, (title, composer) in enumerate(pieces)]


@pytest.mark.parametrize("title, composer, pieces", [
    (("elise",), (), FUR_ELISE),
    (("elise",), ("beethoven",), FUR_ELISE),
    (("mountain", "king"), (), MOUNTAIN_KING),
    (("hotel", "california"), (), (("Hotel California", "Eagles"), ("Hotel California V2", "Eagles"))),
])
def test_versions_of_one_piece(title, composer, pieces):
    ref = WorkRef(_words(*composer), _words(*title))
    assert same_piece(ref, _candidates(ref, pieces))


@pytest.mark.parametrize("title, composer, pieces", [
    (("breathe",), (), BREATHE),  # разные группы
    (("super", "mario"), (), MARIO),  # автор один, игры разные
    (("symphony",), ("beethoven",), SYMPHONIES),  # композитор назван, номера разные
    (("maria",), (), (("Ave Maria", "Maria Callas"), ("Ave Maria", "Franz Schubert"))),  # общее слово — из заказа
    (("elise",), (), (*FUR_ELISE, ("Fur Elise", ""))),  # у одной версии автора нет — судить не по чему
    (("elise", "waltz"), (), FUR_ELISE),  # название совпало не целиком
    ((), ("beethoven",), FUR_ELISE),  # назван только автор: пьесу выбирает модель
])
def test_different_pieces_are_not_one(title, composer, pieces):
    ref = WorkRef(_words(*composer), _words(*title))
    assert not same_piece(ref, _candidates(ref, pieces))


def test_rivals_are_the_options_the_model_would_judge():
    gap = kn.CHOOSER_CLEAR_GAP
    marks = {"a": 6.0, "b": 6.0 - gap / 2, "c": 6.0 - gap, "d": 1.0}
    ranked = [(points, Option(name, {})) for name, points in marks.items()]
    assert rivals(ranked) == ["a", "b"]
    assert rivals([]) == []


class Model:
    """Модель за ``Chooser``: помнит вопросы и всегда берёт последний вариант."""

    def __init__(self):
        self.asked = []

    def choose(self, question, *, deadline_ms):
        self.asked.append(question.text)
        return Choice(question.ids()[-1], 0.9, "llm")


def _play(work, spelling, pieces):
    model = Model()
    scores = Scores({f"pdmx:{n}": replace(_material(f"pdmx:{n}"), title=title, composer=composer)
                     for n, (title, composer) in enumerate(pieces)})
    dj = SimpleNamespace(work_hits=lambda _work: _hits([], work, spelling), _scores=scores)
    chain = PieceChain(dj, _records({}), lambda _word: ThemeHits(), lambda query, **_kw: ClassicPick(query, False, ""),
                       chooser=DeterministicChooser(model))
    pick, played, _reasons, count = chain.play(work, "", 5, None)
    assert count == len(pieces) and played["named"]
    return pick.melody_id, model.asked


def test_an_order_with_versions_of_one_piece_plays_without_the_model():
    assert _play("элизе", "elise", FUR_ELISE) == ("pdmx:0", [])


def test_an_order_with_different_pieces_still_asks_the_model():
    assert _play("breathe", "breathe", BREATHE) == ("pdmx:2", ["breathe"])
