"""Имя знакомого от своего распознавания там, где облако услышало другое слово (``core/own_names.py``, #7419).

Ролик владельца 28.12.2026, 18:31 МСК: на месте фамилии знакомого Яндекс услышал «лейтенанта», GigaAM — фамилию.
Здесь фамилия выдуманная — «Лотман»: имён знакомых робота в репозитории нет.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]  # rob_box_voice/
sys.path.insert(0, str(_PACKAGE_ROOT))

from rob_box_voice.core.own_names import fix, suspects  # noqa: E402

KNOWN = ("Лотман", "Дениска", "Пётр Сергеевич", "Буран")
#: Слова ролика: облако и своё распознавание на одной записи.
CLOUD = "робот когда увидишь лейтенанта передай что он молодец"
OWN = "робот когда увидишь лотмана передай что он молодец"


def test_the_name_from_the_clip_comes_from_the_own_recognizer():
    assert fix(CLOUD, OWN, KNOWN) == ("робот когда увидишь Лотмана передай что он молодец", 1)


def test_cloud_punctuation_and_other_words_stay_as_the_cloud_heard_them():
    cloud = "Робот, когда увидишь лейтенанта, передай: он молодец!"
    own = "робот когда увидишь лотмана передай он малодец"
    assert fix(cloud, own, KNOWN) == ("Робот, когда увидишь Лотмана, передай: он молодец!", 1)


@pytest.mark.parametrize("cloud,own", [
    (CLOUD, CLOUD),                                                    # оба услышали одно и то же
    (CLOUD, "робот когда увидишь лейтенанта передай что он молодец"),  # своё тоже не слышит имени
    ("когда увидишь лотману передай", "когда увидишь лотмана передай"),  # облако уже назвало знакомого
    ("когда увидишь машу передай", "когда увидишь лотмана передай"),   # облако назвало другое имя - его не трогаем
    ("когда увидишь холодильник передай", "когда увидишь лотмана передай"),  # не похоже по буквам
    ("когда увидишь лейтенанта передай", "когда увидишь майора передай"),  # своё услышало не знакомого
    ("лейтенанта", "лотмана"),                                         # нет соседа - место не найдено
    ("увидишь лейтенанта передай", "увидишь лот мана передай"),        # одно слово стало двумя - не меняем
])
def test_nothing_changes_without_a_known_name_in_the_same_place(cloud, own):
    assert fix(cloud, own, KNOWN) == (cloud, 0)


def test_without_known_people_nothing_changes_and_nobody_waits():
    assert fix(CLOUD, OWN, None) == (CLOUD, 0) and fix(CLOUD, OWN, ()) == (CLOUD, 0)
    assert not suspects(CLOUD, None) and not suspects(CLOUD, ())


def test_a_nickname_is_known_too_and_a_known_name_in_another_case_is_left_alone():
    assert fix("позови денег сюда", "позови дениску сюда", KNOWN) == ("позови Дениску сюда", 1)
    assert fix("передай петре привет", "передай петру привет", KNOWN) == ("передай петре привет", 0)


@pytest.mark.parametrize("text,waits", [
    (CLOUD, True),                             # «лейтенанта» похоже на «Лотман»
    ("робот сколько будет семью восемь", False),
    ("когда увидишь лотмана передай", False),  # имя уже есть, «передай» на «Пётр» не похоже
    ("робот какая сегодня погода", False),
    ("робот поставь песню перестань", False),  # «песню», «перестань» - не «Пётр»
    ("робот лейтенанта", False),               # не о человеке: ни «передай», ни «увидишь»
    ("найди денег", True),                     # «денег» похоже на «Дениску»
    ("", False),
])
def test_the_own_recognizer_is_awaited_only_for_a_word_like_a_known_name(text, waits):
    assert suspects(text, KNOWN) is waits
