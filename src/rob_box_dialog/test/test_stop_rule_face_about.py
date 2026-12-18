"""О человеке в кадре - id его лица в ``about``, имя или кличка - в тексте записи (ядро 0.7.154).

Слово владельца в TG 18.12.2026 13:38Z: «а робот понимает, что аркадный герой курит? модели эта инфа уходит в
размышления?». Стенд HIL №72 (11:53Z): ``observe`` -> «курит», модель сама записала в книжку маршрута «застал курящего
человека с лицом из базы без имени, id 8de909a7» - правило ``stop`` велело класть место и человека в текст записи, и id
лица ушёл в текст. К лицу запись не легла: встретив человека снова не на остановке, модель этого не видит.

Робот теперь кладёт факт и к лицу по полю ``about`` у ``memory_save`` (rob_box_project#6235: копия под владельцем лица,
дело владельцу лиц, ``notes`` у лица в ``faces``). Слово владельца 12:06Z - инструкция, а не страж: правило говорит,
куда класть id, а что записать о ком, решает модель.
"""

from rob_box_dialog import knowledge as kn


def _stop():
    [stop] = [rule for rule in kn.PROMPT_RULES if rule.key == "stop"]
    return stop.text


def test_the_face_id_goes_to_about_and_the_name_stays_in_the_fact():
    text = _stop()
    assert "About someone the camera sees, put the id of their face from `faces` in `about`" in text
    assert "the name or nickname stays in the fact" in text


def test_the_note_comes_back_when_the_person_is_met_again():
    assert "comes back in their `notes` when you meet them again" in _stop()


def test_the_notebook_rule_itself_is_unchanged():
    text = _stop()
    assert "`memory_save` with the place and the person in the fact" in text
    assert "The notes are experience, not a ban: the task still stands for everyone there." in text
