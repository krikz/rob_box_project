"""#5742: короткая латиница от распознавателя русской речи - догадка на звук, а не обрывок реплики.

Робот, 14.12.2026, 09:54:25Z. Владелец говорил с колонкой. В следующем сегменте (4,57 с) Яндекс речи не нашёл в
обеих фазах, запасной распознаватель вернул «Go.», Vosk промолчал. Гейт фразы назвал «Go.» обрывком (``short``),
и робот сказал «Не расслышал, скажи ещё раз» людям, которые говорили не с ним.

Что робот при этом делает - в ``test_robot_speech_gates.py`` (``test_5742_…``); здесь - таблица причин отказа.
"""

from __future__ import annotations

import pytest

from rob_box_voice.stt_fallback import is_short_phrase, short_phrase_reason


@pytest.mark.parametrize("text", ["Go.", "Hm", "ok", "No!", "A4", " ah "])
def test_short_latin_without_cyrillic_is_a_guess_not_a_scrap(text):
    assert short_phrase_reason(text) == "foreign"


@pytest.mark.parametrize("text", ["ро", "пу", "  ау. ", "Oй", "42", "а1"])
def test_short_russian_scrap_or_number_is_still_a_scrap(text):
    """Обрывок русской реплики пишется кириллицей, число - распознанная речь: их переспрашивают, как раньше."""
    assert short_phrase_reason(text) == "short"


@pytest.mark.parametrize("text,reason", [("э", "filler"), ("ммм", "filler"), ("係啊。", "foreign"), (None, "empty")])
def test_noise_reasons_are_as_before(text, reason):
    assert short_phrase_reason(text) == reason


@pytest.mark.parametrize("text", ["abc", "Go ahead", "окей гугл", "привет"])
def test_texts_at_the_threshold_and_longer_are_accepted_as_before(text):
    assert short_phrase_reason(text) is None


@pytest.mark.parametrize("text", ["ро", "Go.", "42", "э", "係啊。", None, "abc", "привет"])
def test_acceptance_does_not_depend_on_the_kind_of_rejection(text):
    """Латиница сменила причину отказа, а не решение: в диалог короткий текст не шёл и не идёт."""
    assert is_short_phrase(text) is (short_phrase_reason(text) is not None)


def test_threshold_is_the_callers():
    assert short_phrase_reason("abc", min_chars=4) == "foreign"
    assert short_phrase_reason("три", min_chars=4) == "short"
